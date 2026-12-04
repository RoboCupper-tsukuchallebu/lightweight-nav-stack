#pragma once

#include <iomanip>
#include <sstream>
#include <string>

namespace lightnav_localization {

// 小数点以下の桁数を決めて数を文字列にする（ログ・status・diagnostics の文面用）。
inline std::string format_fixed(double value, int digits) {
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(digits) << value;
  return stream.str();
}

}  // namespace lightnav_localization
