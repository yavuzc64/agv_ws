// Copyright 2026 agv
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef AGV_NAV_CORE__CUSUM_HPP_
#define AGV_NAV_CORE__CUSUM_HPP_

namespace agv_nav_core
{

/**
 * Tek yonlu CUSUM dedektoru (Page, 1954): g_k = max(0, g_{k-1} + |r_k| - nu), alarm g_k > h.
 * Buyuk hatayi hizli, kucuk ama kalici hatayi gecikmeli yakalar; gurultu ve kisa sarsintilar
 * birikmez (tasarim 6.3).
 */
class Cusum
{
public:
  Cusum(double drift, double threshold);
  double update(double residual);
  void reset();
  double value() const;
  bool isAlarm() const;

private:
  double drift_;       /**< nu: normal calismadaki artik seviyesinin biraz ustu. */
  double threshold_;   /**< h: alarm esigi. */
  double value_{0.0};  /**< g: birikim. */
};

}  // namespace agv_nav_core

#endif  // AGV_NAV_CORE__CUSUM_HPP_
