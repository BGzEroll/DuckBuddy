#pragma once
#include <stdint.h>

namespace transport {
// 共享单线，只有完整且校验通过的请求才授予一次事务。
void init();
bool pending();
void process();
} // namespace transport
