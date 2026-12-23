# mobile_server API (tablet için)

Taban: `http://<robot-ip>:8095/api/v1`. Kimlik doğrulama yok (yalnız yerel ağ). Hatalar: `{"error": {"code": "...", "message": "..."}}`.

| İstek | Anlamı | Hatalar |
|---|---|---|
| `GET /health` | `{ok, ros_connected}` | |
| `GET /status` | `{ros_connected, state, pose, battery, mission, pickup}` | |
| `GET /maps` | `{active, maps[], floors[]}`: `floors` = `[{floor, map_id, active}]` artan kat sırasıyla | |
| `GET /waypoints` | `{map, floor, waypoints:[{id,local_id,name,type,room,floor,map_id,terminal,current,x,y,yaw}]}`: `/agv_manager/all_addresses` (tüm katlar), kat sırasıyla (artan), kat içinde manager sırasıyla. `id` genel kimliktir (`<map_id>/<adres>`, katlar arasında tekil); `local_id` yerel kimlik; `current` robotun bulunduğu kat; `type` her zaman goal; oda numarası varsa `name` içinde parantezle | |
| `POST /mission/start` `{"waypoint_ids":["test/oda_101","oda_401"]}` | 202; `/agv_manager/mission` `start`. Elemanlar genel kimlik, yerel kimlik ya da oda numarası (önce bulunulan kat). 1-30 durak, aynı durak bir kez; sıra manager'da kata ve yakınlığa göre değişebilir (`/status` `mission.stops` gerçek sırayı verir). Eski `{"waypoint_id":"db07"}` tek hedef sayılır. Tek hedef de tek duraklı görevdir; son tesliminden sonra robot terminale döner | 400 `bad_request`, 404 `waypoint_not_found`, 409 `not_idle`/`mission_active`/`map_switching`/`goal_rejected`, 503 `ros_unavailable`/`no_addresses`/`no_state`/`manager_unavailable`, 504 `manager_timeout` |
| `POST /mission/stop` | görevi bırakır (`/agv_manager/cancel`; teslimat ve asansör görevi dahil); robot olduğu yerde kalır, terminale dönmez | 503, 504 |
| `POST /mission/pickup` | "kargo alındı" onayı = `/agv_manager/mission` `confirm` (konsoldaki "Teslim edildi"); tekrar çağrı zararsızdır. Cevap `{pending}`. Durum `status.pickup` ve SSE `pickup`: `{pending, waypoint_id?, name?}`; `mission.phase == waiting_confirm` iken bekler | 409 `pickup_rejected`, 503, 504 |
| `POST /mission/elevator_retry` | kapı beklemesini aynı asansörde bastan başlatır (`retry`); `door_open` iken kapı onayını sunucu yeniden verir, durmuş kabine girişte (`resume`) manager girişi yeniden dener; başka zamanlarda reddedilir | 409 `elevator_changed`, `elevator_rejected` |
| `POST /mission/elevator_unavailable` | "bu asansör kullanılamıyor" (`switch`): manager sıradaki asansöre geçer, yol yoksa reddeder | 409 `elevator_changed`, `elevator_switch_rejected` (mesaj manager'dan) |
| `POST /mission/acknowledge` | HELP çağrısını kapatır (`/agv_manager/acknowledge`) | 503, 504 |
| `POST /mission/elevator_confirm` | bekleyen asansör onayı (`/agv_manager/elevator` `confirm`); `state.elevator_waiting_for` doluyken kullanılır. Gövde `{waiting_for}` (isteğe bağlı): onaylanan adım artık beklenmiyorsa reddedilir | 409 `elevator_changed`, `elevator_rejected` (mesaj manager'dan), 503, 504 |

`state`: `{mode, mode_code, task_state, task_state_code, goal, retry_count, message, map_id, floor, elevator_id, elevator_waiting_for, elevator_stage, elevator_target_floor, elevator_exit_door, elevator_alternatives, mission}`.
`mission` (`status.mission` ve SSE `mission`): `{phase, active, index, total, waiting_confirm, message, stops:[{id,name,floor}]}`. `phase`: `idle`, `driving` (durağa gidiyor), `waiting_confirm` (varıldı, teslim onayı bekleniyor), `returning` (terminale dönüyor). `message`: manager'ın görev mesajı (örneğin durağa ulaşılamadı). Harita değişirken `state.message` "harita degisiyor" içerir ve hedefler `map_switching` ile reddedilir.
`state.mode`: BOOT, IDLE, MANUAL, NAVIGATING, RECOVERING, HELP, FAULT, ELEVATOR. Başlat yalnız IDLE'da kabul edilir.
`state.task_state`: NONE, PLAN, FOLLOW, BLOCKED, RETRY, STUCK, RECOVER, SETTLE, DONE, FAILED, SUSPENDED, RELOCALIZE, GATE, ELEVATOR, ELEVATOR_WAIT.
`state.elevator_waiting_for`: `door_open` (binmek için), `floor_ready` (çıkmak için) ya da boş. Tablet akışı: asansör önüne varınca `door_open` (düğmeler: kapı açık, kullanılamıyor); onaydan sonra kabine giriş sürerken boş; kapı kapalı ya da yol tıkalıysa giriş aşaması durur ve manager `resume` bekler (`state.elevator_stage == 1`, kabine giriş): tablet yalnız tekrar dene ve kullanılamıyor gösterir. `retry` ve `switch` yalnız `door_open` ve bu durmuş girişte kabul edilir (`ElevatorTask.is_door_decision`); `resume` iken `retry` girişi kaldığı yerden yeniden dener. Hedef süreç iki onaydır; manager başka değer (şu an `resume`) yayınlarsa tablet genel "Onayla" gösterir.
`state.elevator_target_floor`: asansörde basılacak kat (ör. `"3"`); manager yayınlamıyorsa boş, tablet kat satırını gizler. Alan adı manager'a eklenecek `ManagerState.elevator_target_floor` (string) ile aynıdır.
`pose`: harita çerçevesinde `{x, y, yaw}` (m, rad).

`mission_result` `{status, waypoint_id, name}` her durak için bir kez gelir; `mission.phase` geçişinden üretilir, bu yüzden konsoldan başlatılan görevler için de gelir: SUCCEEDED (durağa varıldı, `driving` → `waiting_confirm`), ABORTED (durağa ulaşılamadı, robot terminale döner), CANCELED (iptal). Görevin bittiği (terminale varış) `phase`'in `idle`'a dönmesinden okunur; ayrı olay yoktur.

## Canlı akış: SSE `GET /events`
Açık tutulan HTTP bağlantısı (`text/event-stream`). Her olay `event: <ad>` + `data: <json>` satırlarıdır. Bağlanınca `snapshot` (GET /status ile aynı), sonra `state` (anında), `mission` (görev görünümü değişince), `waypoints` (adres listesi değişince, GET /waypoints gövdesi), `pose` ve `battery` (en çok status_push_hz), `mission_result`, `pickup`. `mission_feedback` (kalan mesafe) yalnız sahte ROS'ta gelir.

## Medya katmanı (ses, konuşma, müzik, görsel)
İsteğe bağlıdır; kapalıyken yalnız `media_config {"enabled": false}` gider. Kural yazımı: [media/rules.yaml](../media/rules.yaml).

| İstek | Anlamı | Hatalar |
|---|---|---|
| `GET /media/config` | `media_config` olayıyla aynı gövde | |
| `GET /media/files/<sha256>` | dosya (`Range`, `ETag` destekli) | 404 (yok ya da medya kapalı) |
| `POST /media/enabled` `{"enabled":false,"purge_cache":false}` | yeniden başlatmadan aç/kapat; kalıcı değil | 400 |
| `POST /media/preview` `{"rule_id":"engel","waypoint_id":"db07","floor_key":"3"}` | kuralı araç sürmeden tablete oynat (`waypoint_id` ve asansör katı için `floor_key` isteğe bağlı) | 404 `rule_not_found`, 409 `media_disabled`, 422 `no_content` |

### SSE olayları
Bağlanınca `snapshot` ardından `media_config`, `prefetch`, `scene` gelir.

| Olay | Gövde |
|---|---|
| `media_config` | `{enabled, purge_cache, version, cache_limit_bytes, max_download_kb_s, auto_suspend:{enabled,command_ms,min_kb_s,suspend_s}, pinned:[asset], local:{disconnected?,reconnected?,visual_tap?}}` |
| `prefetch` | `{items:[asset + {role, priority}]}`; `priority` 0 şimdiki durum, 1 geçilebilecek durumlar. Liste öncekinin yerini alır. |
| `scene` | cue gövdesi; sahne yoksa `{"key": null}` |
| `cue` | `{key, id, priority, max_late_ms, speech_delay_ms, sound, speech, music, music_volume, visual, display}` |

`asset`: `{id, type: audio|video|image, sha256, size, delivery: cache|stream, url}`; `url` API tabanına göredir. `sound`, `speech`, `music`, `visual` yoksa `null`.

`music` yalnız `scene` içinde dolu olur: sahne sürdükçe döngüde çalar, sahne değişince (aynı dosya değilse) ya da bağlantı kopunca durur. Müzikli kuralın `preview` isteği `scene` olayı olarak gider ve süre dolunca gerçek sahne geri gelir.

`display.layout`: `corner` (`position`, `size`), `banner` (`edge`), `panel`, `fullscreen` (`dismiss`, `auto_close_s`), `none`; ortak: `loop`, `duration_s`, `scale`, `background`, `text`.


## Ekran metinleri (GET /ui/texts)
`{texts: {anahtar: metin}}`. `config/mobile_server.yaml` içindeki `ui.texts` olduğu gibi döner; tablet her bağlantıda alır, yoksa yerleşik metni kullanır (APK güncellemeden metin değişir). Metinde `{floor}` (asansör hedef katı, `state.elevator_target_floor`) ve `{target}` (seçili hedef adı) kullanılabilir; değeri boşsa o sunucu metni yerine yerleşik metin gösterilir. Satır sonu için `\n`.
Anahtarlar: `mode.<MOD>` (BOOT, IDLE, MANUAL, NAVIGATING, RECOVERING, HELP, FAULT, ELEVATOR), `task.<GÖREV>` (NONE ... ELEVATOR_WAIT), `btn.start` (`{target}`), `btn.start_multi` (`{target}` = "N HEDEF"), `btn.start_none`, `btn.clear`, `btn.cancel`, `btn.ack`, `btn.pickup` (`{target}` = sonraki adım), `pickup.help`, `elevator.confirm.<adım>` (düğme; `door_open`, `floor_ready`, yeni adım adı da olur; `{floor}`), `elevator.help.<adım>` (açıklama; `{floor}`), `elevator.floor` (kat satırı; `{floor}`), `elevator.retry`, `elevator.unavailable`, `mission.stop`, `mission.phase.<evre>`, `mission.map_switching`, `result.succeeded`, `result.canceled`, `result.failed`, `banner.offline`, `error.<kod>`.
