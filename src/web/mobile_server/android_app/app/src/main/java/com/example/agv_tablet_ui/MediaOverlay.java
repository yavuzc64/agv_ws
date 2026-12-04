package com.example.agv_tablet_ui;

import android.content.Context;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Color;
import android.graphics.Rect;
import android.graphics.SurfaceTexture;
import android.media.MediaPlayer;
import android.os.Handler;
import android.os.Looper;
import android.view.Gravity;
import android.view.Surface;
import android.view.TextureView;
import android.view.View;
import android.view.ViewGroup;
import android.widget.FrameLayout;
import android.widget.ImageView;
import android.widget.LinearLayout;
import android.widget.TextView;

import org.json.JSONObject;

import java.io.File;
import java.io.IOException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * Tek gorsel katman: sunucunun "display" ayarina gore konumlanir (corner, banner, panel,
 * fullscreen). Sunucunun ezemeyecegi kurallar: her gorsel tek dokunusla kapanir ve o dokunus alta
 * gecmez; tam ekran disindakiler durum seridini ve alttaki gorev dugmelerini ortmez; yardim/ariza
 * halinde tam ekran koseye dusurulur; taninmayan layout koseye uygulanir.
 */
public class MediaOverlay {

    /** Ekranin ortulmemesi gereken bolgeleri (piksel, katman koordinatinda). */
    public interface Anchors {
        int topInset();

        int bottomInset();

        /** Gorev panelindeki bos alan; gorev paneli gorunmuyorsa null. */
        Rect panelRect();
    }

    public interface Listener {
        void onVisualTapped();

        /** Dongusuz video bitti ya da oynatilamadi. */
        void onVisualEnded(boolean failed);
    }

    private final Context context;
    private final FrameLayout root;
    private final Anchors anchors;
    private final Handler main = new Handler(Looper.getMainLooper());
    private final ExecutorService decoder = Executors.newSingleThreadExecutor();

    private Listener listener;
    private LinearLayout box;
    private FrameLayout mediaFrame;
    private TextView caption;
    private TextureView videoView;
    private MediaPlayer player;
    private Surface surface;
    private JSONObject display;
    private boolean helpMode = false;
    private boolean streaming = false;
    private int contentWidth = 0;
    private int contentHeight = 0;
    /** Her show/hide ile artar; eski gorsele ait gecikmis cagrilar yok sayilir. */
    private int generation = 0;

    public MediaOverlay(Context context, FrameLayout root, Anchors anchors) {
        this.context = context;
        this.root = root;
        this.anchors = anchors;
    }

    public void setListener(Listener value) {
        listener = value;
    }

    /**
     * Gorseli gosterir. asset null ise yalniz yazi; file null ve asset.stream ise url'den akar.
     */
    public void show(MediaAsset asset, File file, String url, JSONObject displaySpec, boolean loop) {
        hide();
        display = displaySpec != null ? displaySpec : new JSONObject();
        String text = display.optString("text", "");
        if (asset == null && text.isEmpty()) return;

        box = new LinearLayout(context);
        box.setClickable(true);
        box.setOnClickListener(v -> {
            if (listener != null) listener.onVisualTapped();
        });
        boolean full = "fullscreen".equals(display.optString("layout"));
        box.setBackgroundColor(color(display.optString("background", ""), full ? Color.BLACK : 0xEE212121));

        if (asset != null) {
            mediaFrame = new FrameLayout(context);
            box.addView(mediaFrame);
            final int shown = generation;
            mediaFrame.addOnLayoutChangeListener((v, l, t, r, b, ol, ot, or, ob) -> main.post(() -> {
                if (shown == generation) fitVideo();
            }));
            if ("video".equals(asset.type)) {
                streaming = file == null;
                addVideo(file != null ? file.getAbsolutePath() : url, loop);
            } else if (file != null) {
                addImage(file);
            }
        }
        if (!text.isEmpty()) {
            caption = new TextView(context);
            caption.setText(text);
            caption.setTextColor(Color.WHITE);
            caption.setGravity(Gravity.CENTER);
            caption.setPadding(dp(8), dp(8), dp(8), dp(8));
            box.addView(caption);
        }
        box.setVisibility(View.INVISIBLE);
        root.addView(box, new FrameLayout.LayoutParams(1, 1));
        relayout();
    }

    public void hide() {
        generation++;
        releaseVideo();
        if (box != null) root.removeView(box);
        box = null;
        mediaFrame = null;
        caption = null;
        videoView = null;
        display = null;
        streaming = false;
        contentWidth = 0;
        contentHeight = 0;
    }

    public boolean isStreaming() {
        return streaming;
    }

    public void setHelpMode(boolean value) {
        if (helpMode == value) return;
        helpMode = value;
        relayout();
    }

    /** Ekran duzeni degisince konumu yeniden hesaplar (bir sonraki dongude). */
    public void relayout() {
        main.post(this::applyLayout);
    }

    public void shutdown() {
        hide();
        decoder.shutdownNow();
    }

    private String effectiveLayout() {
        String layout = display.optString("layout", "corner");
        if ("fullscreen".equals(layout)) return helpMode ? "corner" : layout;
        if ("banner".equals(layout)) return layout;
        if ("panel".equals(layout)) {
            Rect r = anchors.panelRect();
            return r != null && r.height() >= dp(80) ? layout : "corner";
        }
        return "corner";
    }

    private void applyLayout() {
        if (box == null || display == null) return;
        int width = root.getWidth();
        int height = root.getHeight();
        if (width == 0 || height == 0) {
            main.postDelayed(this::applyLayout, 100);
            return;
        }
        String layout = effectiveLayout();
        boolean hasMedia = mediaFrame != null;
        int margin = dp(8);
        int top = anchors.topInset() + margin;
        int bottom = anchors.bottomInset() + margin;
        int available = Math.max(0, height - top - bottom);
        boolean fits = true;

        FrameLayout.LayoutParams p = new FrameLayout.LayoutParams(width, height);
        p.gravity = Gravity.TOP | Gravity.LEFT;
        boolean horizontal = false;

        if ("panel".equals(layout)) {
            Rect r = anchors.panelRect();
            p.width = r.width();
            p.height = r.height();
            p.leftMargin = r.left;
            p.topMargin = r.top;
        } else if ("banner".equals(layout)) {
            horizontal = true;
            p.height = hasMedia ? Math.min(Math.round(height * 0.18f), available)
                    : ViewGroup.LayoutParams.WRAP_CONTENT;
            if ("bottom".equals(display.optString("edge"))) {
                p.gravity = Gravity.BOTTOM | Gravity.LEFT;
                p.bottomMargin = bottom;
            } else {
                p.topMargin = top;
            }
            fits = available >= dp(60);
        } else if ("corner".equals(layout)) {
            boolean small = "small".equals(display.optString("size"));
            float fraction = hasMedia ? (small ? 0.25f : 0.40f) : 0.5f;
            p.width = Math.round(width * fraction);
            if (hasMedia) {
                float aspect = contentWidth > 0 ? (float) contentHeight / contentWidth : 1f;
                int mediaHeight = Math.min(Math.round(p.width * aspect), Math.round(height * 0.4f));
                p.height = Math.min(mediaHeight + (caption != null ? dp(56) : 0), available);
            } else {
                p.height = ViewGroup.LayoutParams.WRAP_CONTENT;
            }
            String position = display.optString("position", "top_right");
            boolean atBottom = position.startsWith("bottom");
            boolean atLeft = position.endsWith("left");
            p.gravity = (atBottom ? Gravity.BOTTOM : Gravity.TOP) | (atLeft ? Gravity.LEFT : Gravity.RIGHT);
            if (atBottom) p.bottomMargin = bottom;
            else p.topMargin = top;
            p.leftMargin = margin;
            p.rightMargin = margin;
            fits = available >= dp(60);
        }

        // Yardim modunda koseye dusen tam ekranin yazisi da kuculur.
        if (caption != null) caption.setTextSize("fullscreen".equals(layout) ? 28 : 18);
        arrange(horizontal, p.height);
        if (!sameParams((FrameLayout.LayoutParams) box.getLayoutParams(), p)) box.setLayoutParams(p);
        // Klavye acikken yer kalmayabilir; video yuzeyi kaybolmasin diye GONE yerine INVISIBLE.
        box.setVisibility(fits ? View.VISIBLE : View.INVISIBLE);
    }

    /** Gorsel ve yazinin kutu icindeki dizilimi: bantta yan yana, digerlerinde alt alta. */
    private void arrange(boolean horizontal, int boxHeight) {
        int orientation = horizontal ? LinearLayout.HORIZONTAL : LinearLayout.VERTICAL;
        box.setOrientation(orientation);
        box.setGravity(Gravity.CENTER);
        if (mediaFrame != null) {
            LinearLayout.LayoutParams m = horizontal
                    ? new LinearLayout.LayoutParams(boxHeight, ViewGroup.LayoutParams.MATCH_PARENT)
                    : new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, 0, 1f);
            setIfChanged(mediaFrame, m);
        }
        if (caption != null) {
            LinearLayout.LayoutParams c = horizontal
                    ? new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f)
                    : new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT,
                    ViewGroup.LayoutParams.WRAP_CONTENT);
            setIfChanged(caption, c);
        }
    }

    private static void setIfChanged(View view, LinearLayout.LayoutParams next) {
        ViewGroup.LayoutParams old = view.getLayoutParams();
        if (old instanceof LinearLayout.LayoutParams && old.width == next.width && old.height == next.height
                && ((LinearLayout.LayoutParams) old).weight == next.weight) return;
        view.setLayoutParams(next);
    }

    private static boolean sameParams(FrameLayout.LayoutParams a, FrameLayout.LayoutParams b) {
        return a.width == b.width && a.height == b.height && a.gravity == b.gravity
                && a.leftMargin == b.leftMargin && a.topMargin == b.topMargin
                && a.rightMargin == b.rightMargin && a.bottomMargin == b.bottomMargin;
    }

    private boolean fill() {
        return display != null && "fill".equals(display.optString("scale"));
    }

    // ---- Sabit gorsel ----

    private void addImage(final File file) {
        final ImageView view = new ImageView(context);
        view.setScaleType(fill() ? ImageView.ScaleType.CENTER_CROP : ImageView.ScaleType.FIT_CENTER);
        mediaFrame.addView(view, new FrameLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));
        final int shown = generation;
        final int maxSide = Math.max(context.getResources().getDisplayMetrics().widthPixels,
                context.getResources().getDisplayMetrics().heightPixels);
        decoder.execute(() -> {
            final Bitmap bitmap = decode(file, maxSide);
            main.post(() -> {
                if (shown != generation) return;
                if (bitmap == null) {
                    ended(true);
                    return;
                }
                view.setImageBitmap(bitmap);
                contentWidth = bitmap.getWidth();
                contentHeight = bitmap.getHeight();
                applyLayout();
            });
        });
    }

    /** Ekrandan buyuk gorseli kuculterek acar; JPEG icin yari bellek (RGB_565). */
    private static Bitmap decode(File file, int maxSide) {
        BitmapFactory.Options options = new BitmapFactory.Options();
        options.inJustDecodeBounds = true;
        BitmapFactory.decodeFile(file.getAbsolutePath(), options);
        int sample = 1;
        while (options.outWidth / sample > maxSide || options.outHeight / sample > maxSide) sample *= 2;
        if ("image/jpeg".equals(options.outMimeType)) options.inPreferredConfig = Bitmap.Config.RGB_565;
        options.inJustDecodeBounds = false;
        options.inSampleSize = sample;
        try {
            return BitmapFactory.decodeFile(file.getAbsolutePath(), options);
        } catch (OutOfMemoryError e) {
            return null;
        }
    }

    // ---- Video ----

    private void addVideo(final String source, final boolean loop) {
        videoView = new TextureView(context);
        final int shown = generation;
        videoView.setSurfaceTextureListener(new TextureView.SurfaceTextureListener() {
            @Override
            public void onSurfaceTextureAvailable(SurfaceTexture texture, int width, int height) {
                if (shown == generation) startVideo(texture, source, loop);
            }

            @Override
            public void onSurfaceTextureSizeChanged(SurfaceTexture texture, int width, int height) {
            }

            @Override
            public boolean onSurfaceTextureDestroyed(SurfaceTexture texture) {
                if (shown == generation) releaseVideo();
                return true;
            }

            @Override
            public void onSurfaceTextureUpdated(SurfaceTexture texture) {
            }
        });
        mediaFrame.addView(videoView, new FrameLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT, Gravity.CENTER));
    }

    private void startVideo(SurfaceTexture texture, String source, boolean loop) {
        releaseVideo();
        final int shown = generation;
        MediaPlayer p = new MediaPlayer();
        try {
            surface = new Surface(texture);
            p.setSurface(surface);
            p.setDataSource(source);
            // Sesli icerik sound/speech ile gelir; videonun kendi sesi kapali.
            p.setVolume(0f, 0f);
            p.setLooping(loop);
            p.setOnVideoSizeChangedListener((mp, w, h) -> {
                if (shown != generation || w <= 0 || h <= 0) return;
                contentWidth = w;
                contentHeight = h;
                applyLayout();
                fitVideo();
            });
            p.setOnPreparedListener(mp -> {
                if (shown == generation) mp.start();
            });
            p.setOnCompletionListener(mp -> main.post(() -> {
                if (shown == generation) ended(false);
            }));
            p.setOnErrorListener((mp, what, extra) -> {
                main.post(() -> {
                    if (shown == generation) ended(true);
                });
                return true;
            });
            p.prepareAsync();
            player = p;
        } catch (IOException | RuntimeException e) {
            p.release();
            main.post(() -> {
                if (shown == generation) ended(true);
            });
        }
    }

    private void fitVideo() {
        if (videoView == null || mediaFrame == null || contentWidth <= 0) return;
        int w = mediaFrame.getWidth();
        int h = mediaFrame.getHeight();
        if (w == 0 || h == 0) return;
        float sx = (float) w / contentWidth;
        float sy = (float) h / contentHeight;
        float scale = fill() ? Math.max(sx, sy) : Math.min(sx, sy);
        int cw = Math.round(contentWidth * scale);
        int ch = Math.round(contentHeight * scale);
        ViewGroup.LayoutParams old = videoView.getLayoutParams();
        if (old.width != cw || old.height != ch) {
            videoView.setLayoutParams(new FrameLayout.LayoutParams(cw, ch, Gravity.CENTER));
        }
    }

    private void releaseVideo() {
        if (player != null) {
            player.release();
            player = null;
        }
        if (surface != null) {
            surface.release();
            surface = null;
        }
    }

    private void ended(boolean failed) {
        if (listener != null) listener.onVisualEnded(failed);
    }

    private static int color(String spec, int fallback) {
        if (spec == null || spec.isEmpty()) return fallback;
        try {
            return Color.parseColor(spec);
        } catch (IllegalArgumentException e) {
            return fallback;
        }
    }

    private int dp(int value) {
        return Math.round(value * context.getResources().getDisplayMetrics().density);
    }
}
