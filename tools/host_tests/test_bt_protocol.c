/* Host-side unit test for bt_parse_line / bt_error_text.
 * Compiled with the host gcc, NOT part of the firmware build. */
#include <stdio.h>
#include <string.h>

#include "bt_protocol.h"

static int failures;
static int checks;

static const char *type_name(uint8_t t)
{
  switch (t)
  {
    case CMD_TYPE_STOP:  return "STOP";
    case CMD_TYPE_QUERY: return "QUERY";
    case CMD_TYPE_ZERO:  return "ZERO";
    case CMD_TYPE_MAZE:  return "MAZE";
    case CMD_TYPE_BYPASS: return "BYPASS";
    case CMD_TYPE_SPEED: return "SPEED";
    case CMD_TYPE_FEATURE: return "FEATURE";
    default:             return "?";
  }
}

static void expect_ok(const char *line, cmd_type_t type, int x, int y)
{
  cmd_msg_t m;
  int r;

  memset(&m, 0xA5, sizeof(m));   /* out must be untouched on failure */
  r = bt_parse_line(line, &m);
  checks++;
  if (r != BT_OK)
  {
    printf("FAIL  %-28s expected OK, got %d\n", line, r);
    failures++;
    return;
  }
  /* Compare the full command payload, including zeroes on bare commands. */
  if ((m.type != (uint8_t)type) ||
      m.x_mm != x || m.y_mm != y)
  {
    printf("FAIL  %-28s expected %s %d %d, got %s %d %d\n", line,
           type_name((uint8_t)type), x, y, type_name(m.type), m.x_mm, m.y_mm);
    failures++;
    return;
  }
  if ((m.reserved != 0U) || (m.reserved2 != 0U))
  {
    printf("FAIL  %-28s reserved fields not zeroed\n", line);
    failures++;
  }
}

static void expect_err(const char *line, int want)
{
  cmd_msg_t m;
  cmd_msg_t before;
  int r;

  memset(&m, 0xA5, sizeof(m));
  memcpy(&before, &m, sizeof(m));
  r = bt_parse_line(line, &m);
  checks++;
  if (r != want)
  {
    printf("FAIL  %-28s expected %d, got %d\n", line, want, r);
    failures++;
    return;
  }
  if (memcmp(&m, &before, sizeof(m)) != 0)
  {
    printf("FAIL  %-28s wrote to *out on failure\n", line);
    failures++;
  }
}

static void show(const char *s)
{
  /* print with escapes so trailing CR/LF cases are readable */
  for (; *s; s++)
  {
    if (*s == '\n') printf("\\n");
    else if (*s == '\r') printf("\\r");
    else if (*s == '\t') printf("\\t");
    else putchar(*s);
  }
}

int main(void)
{
  /* ---- accepted -------------------------------------------------------- */
  cmd_msg_t origin;
  checks++;
  if (bt_parse_line("O 4 5", &origin) != BT_OK || origin.reserved2 != 0U)
  {
    puts("FAIL  O defaults to north");
    failures++;
  }
  checks++;
  if (bt_parse_line("O 4 5 3", &origin) != BT_OK || origin.type != CMD_TYPE_ORIGIN ||
      origin.x_mm != 4 || origin.y_mm != 5 || origin.reserved2 != 3U)
  {
    puts("FAIL  O accepts the west orientation");
    failures++;
  }
  expect_err("O 4 5 90", BT_ERR_RANGE);
  expect_ok("X E 1", CMD_TYPE_FEATURE, 'E', 1);
  expect_ok("x i 0\r\n", CMD_TYPE_FEATURE, 'I', 0);
  expect_err("X E 2", BT_ERR_SYNTAX);
  expect_err("X F 1", BT_ERR_SYNTAX);
  expect_err("X I 1 0", BT_ERR_SYNTAX);
  expect_ok("S", CMD_TYPE_STOP, 0, 0);
  expect_ok("s\n", CMD_TYPE_STOP, 0, 0);
  expect_ok("S \r\n", CMD_TYPE_STOP, 0, 0);
  expect_ok("P\n", CMD_TYPE_QUERY, 0, 0);
  expect_ok("?\n", CMD_TYPE_QUERY, 0, 0);
  /* 'Z' is the untethered counterpart of the console 'c' key: clear the path
   * and zero the pose without a power cycle (which would drop the BT link). */
  expect_ok("Z", CMD_TYPE_ZERO, 0, 0);
  expect_ok("z\n", CMD_TYPE_ZERO, 0, 0);
  expect_ok("Z \r\n", CMD_TYPE_ZERO, 0, 0);
  /* 'M' is the maze run: (x_mm, y_mm) carry a CELL (col, row), not millimetres,
   * and a bare 'M' means "use the compiled default goal" (0, 0 = default). */
  expect_ok("M\n", CMD_TYPE_MAZE, 0, 0);
  expect_ok("M", CMD_TYPE_MAZE, 0, 0);
  expect_ok("m 2 1\n", CMD_TYPE_MAZE, 2, 1);
  expect_ok("M 1 2", CMD_TYPE_MAZE, 1, 2);
  expect_ok("M   3   2  \r\n", CMD_TYPE_MAZE, 3, 2);
  expect_ok("M 1 1", CMD_TYPE_MAZE, 1, 1);              /* corner cell: legal */
  expect_ok("M 32 32", CMD_TYPE_MAZE, 32, 32);          /* capacity boundary */
  /* 'U' toggles the collision-gate bypass over Bluetooth; until 2026-12-06
   * this was USB-console only, so every field run needed the cable. */
  expect_ok("U\n", CMD_TYPE_BYPASS, 0, 0);
  expect_ok("u", CMD_TYPE_BYPASS, 0, 0);
  expect_ok("U \r\n", CMD_TYPE_BYPASS, 0, 0);
  /* Explicit set (2026-12-06, web UI): y_mm = 1 marks it, x_mm is the value. */
  expect_ok("U 1", CMD_TYPE_BYPASS, 1, 1);
  expect_ok("u 0\n", CMD_TYPE_BYPASS, 0, 1);
  /* 'V' cruise speed (2026-12-08): bare = report, "V <mm/s>" = set. */
  expect_ok("V", CMD_TYPE_SPEED, 0, 0);
  expect_ok("v \r\n", CMD_TYPE_SPEED, 0, 0);
  expect_ok("V 180", CMD_TYPE_SPEED, 180, 1);
  expect_ok("v  60\n", CMD_TYPE_SPEED, 60, 1);          /* lower bound */
  expect_ok("V 360", CMD_TYPE_SPEED, 360, 1);           /* upper bound */
  expect_err("V 59", BT_ERR_RANGE);
  expect_err("V 361", BT_ERR_RANGE);
  expect_err("V 2400", BT_ERR_RANGE);                   /* typo is refused, not clamped */
  expect_err("V -100", BT_ERR_RANGE);
  expect_err("V x", BT_ERR_SYNTAX);
  expect_err("V 180 1", BT_ERR_SYNTAX);
  expect_ok("V180", CMD_TYPE_SPEED, 180, 1);            /* like "U1": no space needed */

  expect_err("G 0 1400", BT_ERR_SYNTAX);
  expect_err("N 2", BT_ERR_SYNTAX);
  /* ---- rejected: syntax ------------------------------------------------ */
  expect_err("", BT_ERR_SYNTAX);
  expect_err("\n", BT_ERR_SYNTAX);
  expect_err("\r\n", BT_ERR_SYNTAX);
  expect_err("    ", BT_ERR_SYNTAX);
  expect_err("   \n", BT_ERR_SYNTAX);
  expect_err("X 1 2", BT_ERR_SYNTAX);              /* unknown command */
  expect_err("S x", BT_ERR_SYNTAX);
  expect_err("Z x", BT_ERR_SYNTAX);                /* 'Z' takes no argument */
  expect_err("?x", BT_ERR_SYNTAX);
  expect_err("P 1", BT_ERR_SYNTAX);
  expect_err("M 2", BT_ERR_SYNTAX);                /* row missing: cells come in pairs */
  expect_err("M 2 ", BT_ERR_SYNTAX);
  expect_err("M 2 1 3", BT_ERR_SYNTAX);            /* trailing junk */
  expect_err("M x", BT_ERR_SYNTAX);
  expect_err("U 2", BT_ERR_RANGE);                 /* explicit form is 0 or 1 */
  expect_err("U x", BT_ERR_SYNTAX);
  expect_err("U 1 1", BT_ERR_SYNTAX);

  /* ---- rejected: range ------------------------------------------------- */
  expect_err("M 0 1", BT_ERR_RANGE);               /* cells are 1-based */
  expect_err("M 1 0", BT_ERR_RANGE);
  expect_err("M 33 1", BT_ERR_RANGE);              /* flood_nav's 32x32 capacity */
  expect_err("M 1 -1", BT_ERR_RANGE);

  expect_err("M 999999999999999999999 1", BT_ERR_RANGE);
  /* ---- NULL arguments -------------------------------------------------- */
  {
    cmd_msg_t m;
    checks++;
    if (bt_parse_line(NULL, &m) != BT_ERR_SYNTAX) { printf("FAIL  NULL line\n"); failures++; }
    checks++;
    if (bt_parse_line("S", NULL) != BT_ERR_SYNTAX) { printf("FAIL  NULL out\n"); failures++; }
  }

  /* ---- error text ------------------------------------------------------ */
  {
    const char *codes[] = { "ok", "syntax", "range", "busy", "unknown" };
    int vals[] = { BT_OK, BT_ERR_SYNTAX, BT_ERR_RANGE, BT_ERR_BUSY, -999 };
    int i;
    for (i = 0; i < 5; i++)
    {
      const char *t = bt_error_text(vals[i]);
      checks++;
      if (t == NULL || strcmp(t, codes[i]) != 0)
      {
        printf("FAIL  bt_error_text(%d) = %s\n", vals[i], t ? t : "(null)");
        failures++;
      }
    }
  }

  (void)show;
  printf("\n%d checks, %d failures\n", checks, failures);
  return failures ? 1 : 0;
}
