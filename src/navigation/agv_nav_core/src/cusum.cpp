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

#include "agv_nav_core/cusum.hpp"

#include <algorithm>
#include <cmath>

namespace agv_nav_core
{

/** Dedektoru kayma (nu) ve esik (h) degerleriyle kurar. */
Cusum::Cusum(double drift, double threshold)
: drift_(drift), threshold_(threshold)
{
}

/** Yeni artigi birikime ekler ve birikimi dondurur. */
double Cusum::update(double residual)
{
  value_ = std::max(0.0, value_ + std::abs(residual) - drift_);
  return value_;
}

/** Birikimi sifirlar (komut sifirken ve hizlanma rampasinin basinda). */
void Cusum::reset()
{
  value_ = 0.0;
}

/** Birikimi dondurur. */
double Cusum::value() const
{
  return value_;
}

/** Birikim esigi astiysa true dondurur. */
bool Cusum::isAlarm() const
{
  return value_ > threshold_;
}

}  // namespace agv_nav_core
