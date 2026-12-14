#include "commands.h"
#include "amr_config.h"
#include <string.h>

static const char *skip_space(const char *text)
{
    while (*text == ' ' || *text == '\t') ++text;
    return text;
}

static bool digit(char c)
{
    return c >= '0' && c <= '9';
}

static bool keyword(const char *text, const char *word)
{
    const size_t size = strlen(word);
    return strncmp(text, word, size) == 0 && *skip_space(text + size) == '\0';
}

static const char *read_number(const char *text, unsigned maximum, unsigned decimals, int16_t *out)
{
    const bool negative = *text == '-';
    if (negative || *text == '+') {
        if (decimals == 0U) return NULL;
        ++text;
    }
    unsigned whole = 0U, fraction = 0U, places = 0U;
    bool seen = false;
    for (; digit(*text); ++text) {
        whole = whole * 10U + (unsigned)(*text - '0');
        if (whole > maximum) return NULL;
        seen = true;
    }
    if (*text == '.' && decimals != 0U) {
        for (++text; digit(*text); ++text) {
            if (++places > decimals) return NULL;
            fraction = fraction * 10U + (unsigned)(*text - '0');
            seen = true;
        }
    }
    if (!seen || (whole == maximum && fraction != 0U)) return NULL;
    for (unsigned i = 0U; i < decimals; ++i) whole *= 10U;
    for (; places < decimals; ++places) fraction *= 10U;
    const int32_t value = (int32_t)(whole + fraction);
    *out = (int16_t)(negative ? -value : value);
    return text;
}

bool ParseVehicleCommand(const char *text, Cmd_t *command)
{
    Cmd_t parsed = {0};
    text = skip_space(text);
    if (*text == '\0') return false;
    if (keyword(text, "STOP") || keyword(text, "S")) {
        parsed.kind = 'S';
    } else if (keyword(text, "START")) {
        parsed.kind = 'A';
    } else if (keyword(text, "HOME")) {
        parsed.kind = 'H';
    } else if (keyword(text, "MODE")) {
        parsed.kind = 'M';
    } else if (strncmp(text, "OLED", 4U) == 0 && skip_space(text + 4) != text + 4) {
        const char *value = skip_space(text + 4);
        if (!keyword(value, "0") && !keyword(value, "1")) return false;
        parsed.kind = 'O';
        parsed.a = *value - '0';
    } else if (strncmp(text, "ORIGIN", 6U) == 0 && skip_space(text + 6) != text + 6) {
        const char *end = read_number(skip_space(text + 6), AMR_MAZE_CELLS - 1u, 0u, &parsed.a);
        if (end == NULL || skip_space(end) == end) return false;
        end = read_number(skip_space(end), AMR_MAZE_CELLS - 1u, 0u, &parsed.b);
        if (end == NULL || skip_space(end) == end) return false;
        end = read_number(skip_space(end), 270u, 0u, &parsed.heading_deg);
        if (end == NULL || *skip_space(end) != '\0' || parsed.heading_deg % 90 != 0) return false;
        parsed.kind = 'Z';
    } else if ((strncmp(text, "GOTO", 4U) == 0 || strncmp(text, "EXIT", 4U) == 0) &&
               skip_space(text + 4) != text + 4) {
        const unsigned maximum = *text == 'E' ? 4U : 3U;
        const char *end = read_number(skip_space(text + 4), maximum, 3U, &parsed.a);
        if (end == NULL || skip_space(end) == end) return false;
        end = read_number(skip_space(end), maximum, 3U, &parsed.b);
        if (end == NULL || *skip_space(end) != '\0') return false;
        parsed.kind = *text == 'E' ? 'X' : 'G';
    } else {
        parsed.kind = *text;
        const bool straight = *text == 'F' || *text == 'B';
        if (!straight && *text != 'L' && *text != 'R') return false;
        const char *end = read_number(skip_space(text + 1), straight ? 3000U : 360U, 0U, &parsed.a);
        if (!end || *skip_space(end) != '\0' || parsed.a == 0) return false;
    }
    *command = parsed;
    return true;
}
