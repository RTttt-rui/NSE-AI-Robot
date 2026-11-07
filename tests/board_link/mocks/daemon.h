#pragma once
#include <stdint.h>
typedef struct {int online;} DaemonInstance;
typedef struct {void(*callback)(void*);void *owner_id;uint16_t reload_count;} Daemon_Init_Config_s;
DaemonInstance *DaemonRegister(Daemon_Init_Config_s*);
void DaemonReload(DaemonInstance*);
uint8_t DaemonIsOnline(DaemonInstance*);
