#ifndef PART2_COMMANDS_H
#define PART2_COMMANDS_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t id;
    int16_t a;
    int16_t b;
    char kind;
    int16_t heading_deg;
} Cmd_t;

/* GOTO/EXIT arguments become signed mm. ORIGIN keeps cell indices and degrees. */
bool ParseVehicleCommand(const char *text, Cmd_t *command);

#endif
