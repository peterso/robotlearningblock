#pragma once
#include "WiFiClient.h"
enum t_httpUpdate_return { HTTP_UPDATE_FAILED, HTTP_UPDATE_NO_UPDATES, HTTP_UPDATE_OK };
struct HTTPUpdateStub {
  t_httpUpdate_return update(WiFiClient&, const char*) { return HTTP_UPDATE_NO_UPDATES; }
  int getLastError() { return 0; }
  String getLastErrorString() { return ""; }
};
extern HTTPUpdateStub httpUpdate;
