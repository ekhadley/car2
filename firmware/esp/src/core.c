#include "core.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

// Measured in the car on 2026-12-28 and 29
#define NM_PER_MV 0.00597f       // of red minus green, at the pins, with the relays off
#define NM_AT_EQUAL 0.11f        // what the computer reports when red and green are equal
#define MIDDLE_BLACK 204         // levels for 2.516 V on each wire
#define MIDDLE_WHITE 206
#define NM_AT_MIDDLE 0.21f       // what the computer reports at those levels
#define NM_PER_STEP 0.098f       // one level up on black and one down on white
// Limits. Claude's choices, see "Limits in the programs" in notes/power_steering_computer.md
#define MAX_PUSH 3.0f            // Nm
#define GROW 15.0f               // Nm per second, away from zero
#define SHRINK 15.0f             // Nm per second, toward zero
#define PUSH_TIMEOUT 100000   // microseconds without an "on" until the push goes away
#define MAX_SHIFT 49             // steps, the top of the output range
#define SUM_LOW 3097             // mV, red plus green at the pins: 4.6 V and 5.6 V at the sensor. The car's computer allows 4.85 to 5.35 V
#define SUM_HIGH 3770
#define SENSOR_TIMEOUT 10000     // microseconds of bad signals until the relays go back
#define LISTENING 1000000        // microseconds without a command until the readings stop. The USB chip repeated old data when it was sent readings that nobody took
#define SETTLE 30000             // microseconds for the relays to stop bouncing

static float limit(float value, float low, float high) {
    return value < low ? low : value > high ? high : value;
}

static void set_levels(Core *core) {
    float shift = limit((core->hands + core->push - NM_AT_MIDDLE) / NM_PER_STEP, -MAX_SHIFT, MAX_SHIFT);
    int half_steps = (int)lroundf(2 * shift);   // moving only one of the wires makes a half step
    int white = (int)floorf(half_steps / 2.0f);
    core->black = MIDDLE_BLACK + half_steps - white;
    core->white = MIDDLE_WHITE - white;
}

void core_start(Core *core, uint32_t now) {
    memset(core, 0, sizeof *core);
    core->mode = OFF;
    core->hands = NM_AT_MIDDLE;
    core->last_push = core->last_good = core->switched = core->last_step = now;
    set_levels(core);
}

void core_step(Core *core, uint32_t now, int red, int green, const Command *command) {
    float seconds = (uint32_t)(now - core->last_step) / 1e6f;
    core->last_step = now;
    core->red = red;
    core->green = green;
    core->sensor_ok = red + green > SUM_LOW && red + green < SUM_HIGH;
    if (core->sensor_ok) {
        core->hands = NM_PER_MV * (red - green) + NM_AT_EQUAL;
        core->last_good = now;
    }

    if (command) {
        core->number = command->number;
        core->last_heard = now;
        core->listening = true;
        if (command->kind == COMMAND_OFF) core->mode = OFF;
        if (command->kind == COMMAND_START && core->mode == OFF && core->sensor_ok) {
            core->mode = SWITCHING;
            core->switched = now;
        }
        if (command->kind == COMMAND_ON) {
            core->wanted = limit(command->push, -MAX_PUSH, MAX_PUSH);
            core->last_push = now;
        }
    }
    if ((uint32_t)(now - core->last_heard) >= LISTENING) core->listening = false;
    if ((uint32_t)(now - core->last_push) >= PUSH_TIMEOUT) core->wanted = 0;
    if (core->mode == SWITCHING && (uint32_t)(now - core->switched) >= SETTLE) core->mode = PASS;
    if ((core->mode == SWITCHING || core->mode == PASS) && (uint32_t)(now - core->last_good) >= SENSOR_TIMEOUT) core->mode = FAULT;

    if (core->mode == PASS) {
        bool shrinking = core->wanted * core->push < 0 || fabsf(core->wanted) < fabsf(core->push);
        float target = core->wanted * core->push < 0 ? 0 : core->wanted;   // through zero first, then grow on the other side
        float most = (shrinking ? SHRINK : GROW) * seconds;
        core->push += limit(target - core->push, -most, most);
    } else {
        core->push = 0;
        if (core->mode != SWITCHING) core->wanted = 0;
    }
    core->relays = core->mode == SWITCHING || core->mode == PASS;
    set_levels(core);
}

// Every line in both directions ends in * and four hex digits: the CRC-16/CCITT of what stands before the *, as Python's binascii.crc_hqx(text, 0xFFFF)
static unsigned checksum(const char *text, int length) {
    unsigned crc = 0xFFFF;
    for (int i = 0; i < length; i++) {
        crc ^= (unsigned)(unsigned char)text[i] << 8;
        for (int bit = 0; bit < 8; bit++) crc = (crc & 0x8000 ? crc << 1 ^ 0x1021 : crc << 1) & 0xFFFF;
    }
    return crc;
}

bool parse_command(const char *line, Command *command) {
    static const char *const names[] = {"off", "start", "on", "ask", "crash", "hang"};
    const char *star = strrchr(line, '*');
    unsigned sum;
    char name[8];
    int push = 0;
    if (!star || strlen(star) != 5 || sscanf(star + 1, "%4x", &sum) != 1 || sum != checksum(line, (int)(star - line))) return false;
    if (sscanf(line, "%d %7[a-z] %d", &command->number, name, &push) < 2) return false;
    command->push = push / 1000.0f;   // sent in thousandths of a Nm
    for (int kind = 0; kind < 6; kind++) {
        if (strcmp(name, names[kind]) == 0) {
            command->kind = kind;
            return true;
        }
    }
    return false;
}

static const char *const modes[] = {"off", "switching", "pass", "fault"};

int format_status(char *text, int size, const Core *core, int slowest, uint32_t uptime_ms, int reset_reason) {
    int n = snprintf(text, size, "%d %d %s %d %d %d %d %d %d %d %u %d", core->number, VERSION, modes[core->mode], (int)lroundf(core->push * 1000), (int)lroundf(core->hands * 1000), core->red, core->green, core->black, core->white, slowest, (unsigned)uptime_ms, reset_reason);
    return n + snprintf(text + n, size - n, "*%04x\n", checksum(text, n));
}

bool collect(Readings *readings, const Core *core, uint32_t uptime_ms) {
    if (readings->count == BLOCK || !core->listening) readings->count = 0;
    if (!core->listening) return false;
    if (readings->count == 0) readings->start_ms = uptime_ms;
    readings->mode = core->mode;
    readings->red[readings->count] = core->red;
    readings->green[readings->count] = core->green;
    return ++readings->count == BLOCK;
}

// "r", the time of the first reading, the mode, and three hex digits each for red and green of every reading
int format_readings(char *text, int size, const Readings *readings) {
    int n = snprintf(text, size, "r %u %s ", (unsigned)readings->start_ms, modes[readings->mode]);
    for (int i = 0; i < readings->count; i++) n += snprintf(text + n, size - n, "%03x%03x", readings->red[i] & 0xFFF, readings->green[i] & 0xFFF);
    return n + snprintf(text + n, size - n, "*%04x\n", checksum(text, n));
}
