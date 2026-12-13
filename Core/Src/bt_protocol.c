/* -----------------------------------------------------------------------------
 * bt_protocol.c - command parser for the text downlink described in bt_protocol.h.
 *
 * Deliberately a pure function: no HAL, no queue, no state.  The BT RX task
 * feeds it one assembled line at a time, which is what makes every rejection
 * path (syntax, range, missing parameter, junk characters) testable without
 * a radio and without a scheduler.
 *
 * ACCEPTED GRAMMAR (case-insensitive letter, runs of spaces allowed)
 *     G <x_mm> <y_mm>     absolute target
 *     M [<col> <row>]     maze run to a cell (bare M = compiled default goal)
 *     S                   stop
 *     P                   report pose
 *     ?                   help
 * A trailing '\n' and/or '\r' is ignored, leading/trailing spaces are ignored,
 * and NOTHING else is allowed after the last token - trailing junk is a syntax
 * error rather than being silently ignored, so a typo is reported instead of
 * driving the car somewhere unexpected.
 *
 * "?" IS PARSED AS A QUERY, not as a fourth message type.  Q_Cmd has exactly
 * three types and the layout is a locked 8-byte contract; inventing a HELP type
 * would change that contract to carry an enum nobody consumes.  The reply layer
 * (BT TX) is what turns a query into "here is the pose" plus "here is the help
 * text", so the distinction lives where it is actually used.
 * -------------------------------------------------------------------------- */

#include "bt_protocol.h"

static int bt_is_space(char c)
{
  return ((c == ' ') || (c == '\t')) ? 1 : 0;
}

static int bt_is_digit(char c)
{
  return ((c >= '0') && (c <= '9')) ? 1 : 0;
}

/* Skip any run of spaces. */
static void bt_skip_spaces(const char **pp)
{
  const char *p = *pp;
  while (bt_is_space(*p) != 0)
  {
    p++;
  }
  *pp = p;
}

/* Is the rest of the line empty (only terminator / spaces left)?
 *
 * Everything AFTER the terminator must be empty too: the line contract is "one
 * command per NUL-terminated string", and accepting "G 1 2\nXYZ" would mean the
 * parser silently ignores a second command instead of reporting it.  The BT RX
 * layer splits on '\n' anyway, so this only ever rejects genuinely malformed
 * input - which is the point. */
static int bt_at_end(const char *p)
{
  bt_skip_spaces(&p);

  if (*p == '\0')
  {
    return 1;
  }

  if ((*p == '\n') || (*p == '\r'))
  {
    p++;
    while ((*p == '\n') || (*p == '\r') || (bt_is_space(*p) != 0))
    {
      p++;
    }
    return (*p == '\0') ? 1 : 0;
  }

  return 0;
}

/* Parse one signed decimal integer.  Rejects an empty or non-numeric token, and
 * stops at the first non-digit so the caller can check the separator.
 *
 * The accumulator is wide on purpose: "G 99999999 0" must be caught by the range
 * check and reported as BT_ERR_RANGE, never wrap into a valid-looking int16. */
static int bt_parse_int(const char **pp, int32_t *out)
{
  const char *p = *pp;
  int32_t value = 0;
  int32_t sign = 1;
  uint8_t digits = 0U;

  if (*p == '-')
  {
    sign = -1;
    p++;
  }
  else if (*p == '+')
  {
    p++;
  }

  while (bt_is_digit(*p) != 0)
  {
    /* Saturate instead of overflowing: sign and magnitude are preserved well
     * past BT_MAZE_MAX_CELL, which is all the range check needs. */
    if (value < 100000000)
    {
      value = (value * 10) + (int32_t)(*p - '0');
    }
    digits++;
    p++;
  }

  if (digits == 0U)
  {
    return BT_ERR_SYNTAX;
  }

  /* A token glued to the next one ("G 1x 2") is not a number. */
  if ((*p != '\0') && (*p != '\n') && (*p != '\r') && (bt_is_space(*p) == 0))
  {
    return BT_ERR_SYNTAX;
  }

  *out = value * sign;
  *pp = p;
  return BT_OK;
}

int bt_parse_line(const char *line, cmd_msg_t *out)
{
  const char *p = line;
  char cmd;

  if ((line == NULL) || (out == NULL))
  {
    return BT_ERR_SYNTAX;
  }

  bt_skip_spaces(&p);

  if ((*p == '\0') || (*p == '\n') || (*p == '\r'))
  {
    /* Empty line: a terminal sends one for a bare Enter.  Reject it rather than
     * treating it as a command. */
    return BT_ERR_SYNTAX;
  }

  cmd = *p;
  p++;

  /* Case-insensitive command letter. */
  if ((cmd >= 'a') && (cmd <= 'z'))
  {
    cmd = (char)(cmd - 'a' + 'A');
  }

  switch (cmd)
  {
    case 'S':
      if (bt_at_end(p) == 0)
      {
        return BT_ERR_SYNTAX;
      }
      *out = (cmd_msg_t){.type = CMD_TYPE_STOP};
      return BT_OK;

    case 'M':
    {
      /* "M"            -> default goal from maze.h (x_mm = y_mm = 0)
       * "M <col> <row>" -> that cell.  Two integers or none: one alone is a
       * typo, and rejecting it is cheaper than driving to a guessed cell. */
      int32_t col = 0;
      int32_t row = 0;
      int st;

      bt_skip_spaces(&p);

      if (bt_at_end(p) != 0)
      {
        out->type = (uint8_t)CMD_TYPE_MAZE;
        out->reserved = 0U;
        out->x_mm = 0;
        out->y_mm = 0;
        out->reserved2 = 0U;
        return BT_OK;
      }

      st = bt_parse_int(&p, &col);
      if (st != BT_OK)
      {
        return st;
      }
      if (bt_is_space(*p) == 0)
      {
        return BT_ERR_SYNTAX;   /* row missing */
      }
      bt_skip_spaces(&p);

      st = bt_parse_int(&p, &row);
      if (st != BT_OK)
      {
        return st;
      }
      if (bt_at_end(p) == 0)
      {
        return BT_ERR_SYNTAX;
      }
      if ((col < 1) || (col > BT_MAZE_MAX_CELL) ||
          (row < 1) || (row > BT_MAZE_MAX_CELL))
      {
        return BT_ERR_RANGE;    /* cells are 1-based, so 0 is out of range */
      }

      out->type = (uint8_t)CMD_TYPE_MAZE;
      out->reserved = 0U;
      out->x_mm = (int16_t)col;
      out->y_mm = (int16_t)row;
      out->reserved2 = 0U;
      return BT_OK;
    }

    case 'Z':
      if (bt_at_end(p) == 0)
      {
        return BT_ERR_SYNTAX;
      }
      out->type = (uint8_t)CMD_TYPE_ZERO;
      out->reserved = 0U;
      out->x_mm = 0;
      out->y_mm = 0;
      out->reserved2 = 0U;
      return BT_OK;

    case 'P':
    case '?':
      if (bt_at_end(p) == 0)
      {
        return BT_ERR_SYNTAX;
      }
      out->type = (uint8_t)CMD_TYPE_QUERY;
      out->reserved = 0U;
      out->x_mm = 0;
      out->y_mm = 0;
      out->reserved2 = 0U;
      return BT_OK;

    case 'U':
      /* Collision-gate bypass over the Bluetooth link.  Until 2026-12-06 this
       * existed only as the USB console key 'u', which meant every field run
       * needed the ST-Link cable; the whole point of the Bluetooth command set
       * is an untethered run.
       *   "U"   toggles, exactly like the console key  (y_mm = 0)
       *   "U 0" / "U 1" set it explicitly                 (y_mm = 1, x_mm = value)
       * The explicit form exists for the web UI: a toggle sent twice by a
       * retrying client would silently cancel itself. */
    {
      int16_t val = 0;
      int16_t explicit_set = 0;

      bt_skip_spaces(&p);
      if (bt_at_end(p) == 0)
      {
        int32_t v = 0;
        int st = bt_parse_int(&p, &v);

        if ((st != BT_OK) || (bt_at_end(p) == 0))
        {
          return BT_ERR_SYNTAX;
        }
        if ((v != 0) && (v != 1))
        {
          return BT_ERR_RANGE;
        }
        val = (int16_t)v;
        explicit_set = 1;
      }
      out->type = (uint8_t)CMD_TYPE_BYPASS;
      out->reserved = 0U;
      out->x_mm = val;
      out->y_mm = explicit_set;
      out->reserved2 = 0U;
      return BT_OK;
    }

    case 'O':
      /* Set start cell and heading (2026-12-11).
       *   "O <col> <row> [<heading>]"
       * Heading is 0=N, 1=E, 2=S, 3=W; defaults to north. */
    {
      int32_t col = 0;
      int32_t row = 0;
      int32_t heading = 0;
      int st;

      bt_skip_spaces(&p);
      st = bt_parse_int(&p, &col);
      if (st != BT_OK)
      {
        return st;
      }
      if (bt_is_space(*p) == 0)
      {
        return BT_ERR_SYNTAX;
      }
      bt_skip_spaces(&p);

      st = bt_parse_int(&p, &row);
      if (st != BT_OK)
      {
        return st;
      }

      /* Heading is optional. */
      bt_skip_spaces(&p);
      if (bt_at_end(p) == 0)
      {
        st = bt_parse_int(&p, &heading);
        if ((st != BT_OK) || (bt_at_end(p) == 0))
        {
          return BT_ERR_SYNTAX;
        }
      }

      if ((col < 1) || (col > BT_MAZE_MAX_CELL) ||
          (row < 1) || (row > BT_MAZE_MAX_CELL))
      {
        return BT_ERR_RANGE;
      }
      if ((heading < 0) || (heading > 3))
      {
        return BT_ERR_RANGE;
      }

      out->type = (uint8_t)CMD_TYPE_ORIGIN;
      out->reserved = 0U;
      out->x_mm = (int16_t)col;
      out->y_mm = (int16_t)row;
      out->reserved2 = (uint16_t)heading;
      return BT_OK;
    }

    case 'X':
    {
      if (!bt_is_space(*p)) { return BT_ERR_SYNTAX; }
      bt_skip_spaces(&p);
      char feature = *p;
      if (feature >= 'a' && feature <= 'z') { feature -= 'a' - 'A'; }
      if (feature != 'E' && feature != 'I') { return BT_ERR_SYNTAX; }
      if (!bt_is_space(*++p)) { return BT_ERR_SYNTAX; }
      bt_skip_spaces(&p);
      if ((*p != '0' && *p != '1') || !bt_at_end(p + 1)) { return BT_ERR_SYNTAX; }
      *out = (cmd_msg_t){.type = CMD_TYPE_FEATURE, .x_mm = feature, .y_mm = *p - '0'};
      return BT_OK;
    }

    case 'V':
      /* Cruise speed for speed tests (2026-12-08).
       *   "V"         report the current value          (y_mm = 0)
       *   "V <mm/s>"  set it, BT_SPEED_MIN..MAX_MM_S     (y_mm = 1, x_mm = value)
       * Out of range is rejected, not clamped: a typo like "V 2400" must not
       * quietly become "full speed". */
    {
      int16_t val = 0;
      int16_t explicit_set = 0;

      bt_skip_spaces(&p);
      if (bt_at_end(p) == 0)
      {
        int32_t v = 0;
        int st = bt_parse_int(&p, &v);

        if ((st != BT_OK) || (bt_at_end(p) == 0))
        {
          return BT_ERR_SYNTAX;
        }
        if ((v < BT_SPEED_MIN_MM_S) || (v > BT_SPEED_MAX_MM_S))
        {
          return BT_ERR_RANGE;
        }
        val = (int16_t)v;
        explicit_set = 1;
      }
      out->type = (uint8_t)CMD_TYPE_SPEED;
      out->reserved = 0U;
      out->x_mm = val;
      out->y_mm = explicit_set;
      out->reserved2 = 0U;
      return BT_OK;
    }

    default:
      return BT_ERR_SYNTAX;
  }
}

const char *bt_error_text(int code)
{
  switch (code)
  {
    case BT_OK:          return "ok";
    case BT_ERR_SYNTAX:  return "syntax";
    case BT_ERR_RANGE:   return "range";
    case BT_ERR_BUSY:    return "busy";
    default:             return "unknown";
  }
}
