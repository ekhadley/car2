// What the ESP decides, without any hardware, so that the same code also runs on a computer for tests (firmware/esp/test_core.py, fake_car.py).
// Torques are in Nm as the power steering computer reports them, positive is left.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define VERSION 1

enum { OFF, SWITCHING, PASS, FAULT };                              // modes. OFF and FAULT: relays off, the sensor is connected to the computer
// start: switch the relays on. on: set the push, only while they are on, so that an ESP that restarted by itself stays off. ask: change nothing
enum { COMMAND_OFF, COMMAND_START, COMMAND_ON, COMMAND_ASK, COMMAND_CRASH, COMMAND_HANG };

typedef struct {
    int number;   // the laptop counts its commands, and the answer repeats the number
    int kind;
    float push;   // Nm to add, for COMMAND_ON
} Command;

typedef struct {
    int mode;
    float push, wanted;       // Nm: what is added now, and what the laptop asked for last
    float hands;              // Nm from the driver, from the last good sensor reading
    int red, green;           // mV at the pins
    int black, white;         // levels of the two outputs, 0 to 255
    bool relays;
    int number;               // of the last command
    uint32_t last_push, last_good, switched, last_step;   // microseconds
    bool sensor_ok;
} Core;

void core_start(Core *core, uint32_t now);
void core_step(Core *core, uint32_t now, int red, int green, const Command *command);   // command is NULL when no new one came
bool parse_command(const char *line, Command *command);                                 // false if the line is garbled
int format_status(char *text, int size, const Core *core, int slowest, uint32_t uptime_ms, int reset_reason);
