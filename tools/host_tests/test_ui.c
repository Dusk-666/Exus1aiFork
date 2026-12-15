/* Host-side unit test for the map-parameter layer: ui_config.c (presets,
 * validation, CRC) and menu.c (the editor state machine and the text it puts on
 * the 21x8 glass).
 *
 * WHAT IS CHECKED: every rule that decides whether a configuration is legal, the
 * exact strings the operator would see, key handling, scrolling, and that a
 * rejected configuration never replaces the live one.
 * WHAT IS NOT CHECKED: the keys themselves and the flash store - those need the
 * board (buttons.c / ui_config_store.c). */
#include <stdio.h>
#include <string.h>

#include "menu.h"
#include "ui_config.h"

static int failures;
static int checks;

static void check(int cond, const char *what)
{
  checks++;
  if (!cond)
  {
    printf("FAIL  %s\n", what);
    failures++;
  }
}

static void press(menu_t *m, btn_id_t key)
{
  menu_key(m, key, BTN_EV_DOWN);
}

/* ------------------------------------------------------------------------- */
static void test_presets(void)
{
  ui_config_t c;

  ui_config_t legacy = {0};
  legacy.preset = 0U;
  legacy.cols = 3U;
  legacy.rows = 3U;
  ui_config_load_record(&c, &legacy);
  check(c.preset == UI_PRESET_MAZE5 && c.cols == 5U, "legacy cross restores MAZE5");
  check(ui_config_validate(&c) == UI_CONFIG_OK, "migrated preset has valid CRC");

  ui_config_preset(&c, (uint8_t)UI_PRESET_MAZE5);
  check((c.cols == 5U) && (c.rows == 5U), "MAZE5 is 5x5");
  check((c.start_col == 4U) && (c.start_row == 5U), "MAZE5 starts at the assessment origin (4,5)");
  check((c.goal_col == 5U) && (c.goal_row == 1U), "MAZE5 exits top-right");
  check(c.heading == MAZE_NORTH, "MAZE5 faces north");
  check(ui_config_validate(&c) == (int)UI_CONFIG_OK, "MAZE5 validates");
}

static void test_validation(void)
{
  ui_config_t c;

  ui_config_preset(&c, (uint8_t)UI_PRESET_MAZE5);
  c.cols = 0U;
  c.crc = ui_config_crc(&c);
  check(ui_config_validate(&c) == (int)UI_CONFIG_ERR_GRID, "0 columns rejected");

  ui_config_preset(&c, (uint8_t)UI_PRESET_MAZE5);
  c.cols = 33U;
  c.crc = ui_config_crc(&c);
  check(ui_config_validate(&c) == (int)UI_CONFIG_ERR_GRID, "33 columns rejected");

  ui_config_preset(&c, (uint8_t)UI_PRESET_MAZE5);
  c.cell_mm = 299U;
  c.crc = ui_config_crc(&c);
  check(ui_config_validate(&c) == (int)UI_CONFIG_ERR_CELL, "299 mm cell rejected");

  ui_config_preset(&c, (uint8_t)UI_PRESET_MAZE5);
  c.goal_col = 6U;
  c.crc = ui_config_crc(&c);
  check(ui_config_validate(&c) == (int)UI_CONFIG_ERR_CELLS, "exit outside the grid rejected");

  ui_config_preset(&c, (uint8_t)UI_PRESET_MAZE5);
  c.goal_col = c.start_col;
  c.goal_row = c.start_row;
  c.crc = ui_config_crc(&c);
  check(ui_config_validate(&c) == (int)UI_CONFIG_ERR_SAME, "start == exit rejected");

  ui_config_preset(&c, (uint8_t)UI_PRESET_MAZE5);
  c.heading = 4U;
  c.crc = ui_config_crc(&c);
  check(ui_config_validate(&c) == (int)UI_CONFIG_ERR_HEADING, "heading 4 rejected");

  ui_config_preset(&c, (uint8_t)UI_PRESET_MAZE5);
  c.cell_mm = 800U;   /* crc intentionally NOT refreshed */
  check(ui_config_validate(&c) == (int)UI_CONFIG_ERR_CRC, "a stale CRC is rejected");
}

static void test_commit(void)
{
  ui_config_t good;
  ui_config_t bad;

  ui_config_preset(&good, (uint8_t)UI_PRESET_MAZE5);
  check(ui_config_commit(&good) == (int)UI_CONFIG_OK, "valid config commits");
  check(ui_config_get()->cols == 5U, "the RAM copy took the committed value");

  /* A rejected edit must not disturb what is already live. */
  ui_config_preset(&bad, (uint8_t)UI_PRESET_MAZE5);
  bad.cols = 0U;
  check(ui_config_commit(&bad) != (int)UI_CONFIG_OK, "invalid config refused");
  check(ui_config_get()->cols == 5U, "live config unchanged after a refused edit");

  /* Editing a field relabels the config as CUSTOM. */
  ui_config_preset(&good, (uint8_t)UI_PRESET_MAZE5);
  good.goal_col = 4U;
  check(ui_config_commit(&good) == (int)UI_CONFIG_OK, "edited config commits");
  check(ui_config_get()->preset == (uint8_t)UI_PRESET_CUSTOM,
        "an edited config reports CUSTOM, not the preset it started from");
}

static void test_menu_basics(void)
{
  menu_t m;
  ui_config_t c;

  ui_config_preset(&c, (uint8_t)UI_PRESET_MAZE5);
  menu_init(&m, &c);
  menu_render(&m);

  printf("menu row0: [%s]\n", m.line[0]);
  check(strstr(m.line[0], "CFG MAZE5 5x5") != NULL, "title shows preset and grid");
  check(strstr(m.line[1], ">PRESET") != NULL, "row 1 is the selected PRESET field");
  check(strcmp(m.line[7], "K1/2 +/- K3 > K4 SAVE") == 0, "legend row is fixed");
  check(menu_cursor_row(&m) == 1U, "cursor is on row 1");

  /* PRESET restores MAZE5 and drags the whole form with it. */
  press(&m, BTN_NEXT);
  menu_render(&m);
  printf("menu after NEXT on PRESET: [%s] [%s]\n", m.line[0], m.line[1]);
  check(m.cfg.cols == 5U, "preset NEXT switched to MAZE5");
  check(strstr(m.line[0], "MAZE5 5x5") != NULL, "title follows the preset");

  /* Walk to COLS and change it: the label must become CUSTOM. */
  press(&m, BTN_SEL);
  menu_render(&m);
  check(strstr(m.line[2], ">COLS") != NULL, "SEL moved to COLS");
  press(&m, BTN_NEXT);
  menu_render(&m);
  printf("COLS row: [%s]\n", m.line[2]);
  check(m.cfg.cols == 6U, "COLS incremented");
  check(strstr(m.line[0], "CUSTOM") != NULL, "editing a value relabels the config CUSTOM");

  /* CELL clamps at both ends. */
  menu_init(&m, &c);
  m.item = (uint8_t)MENU_ITEM_CELL;
  m.top = 0U;
  press(&m, BTN_NEXT);
  press(&m, BTN_NEXT);
  press(&m, BTN_NEXT);
  press(&m, BTN_NEXT);   /* 700 -> 1100 clamped to 1000 */
  check(m.cfg.cell_mm == UI_CONFIG_CELL_MAX_MM, "cell size clamps at 1000 mm");

  menu_init(&m, &c);
  m.item = (uint8_t)MENU_ITEM_CELL;
  press(&m, BTN_PREV);
  press(&m, BTN_PREV);
  press(&m, BTN_PREV);
  press(&m, BTN_PREV);
  press(&m, BTN_PREV);   /* 700 -> 200 clamped to 300 */
  check(m.cfg.cell_mm == UI_CONFIG_CELL_MIN_MM, "cell size clamps at 300 mm");
}

static void test_menu_scroll(void)
{
  menu_t m;
  ui_config_t c;

  ui_config_preset(&c, (uint8_t)UI_PRESET_MAZE5);
  menu_init(&m, &c);

  check(m.top == 0U, "window starts at the first field");
  check(menu_cursor_row(&m) == 1U, "cursor starts on row 1");

  /* Seven fields in a five-row window: the last two must scroll in. */
  press(&m, BTN_SEL);   /* COLS  */
  press(&m, BTN_SEL);   /* ROWS  */
  press(&m, BTN_SEL);   /* CELL  */
  press(&m, BTN_SEL);   /* START */
  press(&m, BTN_SEL);   /* HEADING -> item 5, must scroll */
  menu_render(&m);
  printf("scrolled: top=%u cursor=%u row5=[%s]\n", (unsigned)m.top,
         (unsigned)menu_cursor_row(&m), m.line[5]);
  check(m.top == 1U, "window scrolled by one");
  check(menu_cursor_row(&m) == 5U, "cursor sits on the last visible row");
  check(strstr(m.line[5], ">HEADING") != NULL, "HEADING is the selected row");

  press(&m, BTN_SEL);   /* GOAL */
  menu_render(&m);
  check(m.cfg.goal_col >= 1U, "the form still holds a legal exit cell");
  check(menu_cursor_row(&m) == 5U, "cursor stays on the last visible row after scrolling further");
}

static void test_menu_actions(void)
{
  menu_t m;
  ui_config_t c;

  ui_config_preset(&c, (uint8_t)UI_PRESET_MAZE5);
  menu_init(&m, &c);
  press(&m, BTN_OK);
  check(menu_take_action(&m) == (uint8_t)MENU_ACTION_SAVE_START,
        "OK on a valid form asks to save and start");
  check(menu_take_action(&m) == (uint8_t)MENU_ACTION_NONE, "the action is consumed once");

  /* Make it invalid: start and exit on the same cell. */
  menu_init(&m, &c);
  m.item = (uint8_t)MENU_ITEM_GOAL;
  m.cfg.goal_col = m.cfg.start_col;
  m.cfg.goal_row = m.cfg.start_row;
  m.cfg.crc = ui_config_crc(&m.cfg);
  press(&m, BTN_OK);
  menu_render(&m);
  printf("invalid form row6: [%s]\n", m.line[6]);
  check(menu_take_action(&m) == (uint8_t)MENU_ACTION_NONE, "invalid form does not start");
  check(m.error != 0, "the error is recorded");
  check(strstr(m.line[6], "start = exit") != NULL, "the error text is shown on row 6");

  /* Long OK leaves without saving. */
  menu_init(&m, &c);
  menu_key(&m, BTN_OK, BTN_EV_LONG);
  check(menu_take_action(&m) == (uint8_t)MENU_ACTION_CANCEL, "long OK cancels");

  /* A long press of any other key does nothing. */
  menu_init(&m, &c);
  menu_key(&m, BTN_SEL, BTN_EV_LONG);
  check(menu_take_action(&m) == (uint8_t)MENU_ACTION_NONE, "long SEL is ignored");
}

static void test_panel(void)
{
  menu_t menu;
  panel_t panel = {0};
  menu_init(&menu, NULL);
  panel_render(&panel, &menu, 0U, 0U, NULL);
  check(strstr(menu.line[0], "BYPASS") && strstr(menu.line[0], "STOP"), "panel mode and stop");
  check(menu.line[1][0] == '>' && strstr(menu.line[4], "OFF"), "start selected, fill off");
  panel_move(&panel, BTN_PREV);
  check(panel.item == PANEL_MORE, "previous wraps to settings");
  panel_move(&panel, BTN_NEXT);
  panel_move(&panel, BTN_NEXT);
  panel.editing = 1U;
  panel_render(&panel, &menu, 1U, 0U, NULL);
  check(menu.line[2][0] == '*' && strstr(menu.line[4], "ON"), "exit editing and fill state");
  menu.cfg.start_col = 1U;
  menu.cfg.start_row = 1U;
  menu.item = MENU_ITEM_START;
  press(&menu, BTN_PREV);
  check(menu.cfg.start_col == menu.cfg.cols && menu.cfg.start_row == menu.cfg.rows,
        "previous wraps from first to last cell");
  panel.editing = 0U;
  panel.more = 1U;
  panel_move(&panel, BTN_NEXT);
  panel_render(&panel, &menu, 0U, 1U, NULL);
  check(menu.line[3][0] == '>' && strstr(menu.line[2], "ON"), "map setup and escape");
}

int main(void)
{
  test_panel();
  test_presets();
  test_validation();
  test_commit();
  test_menu_basics();
  test_menu_scroll();
  test_menu_actions();

  printf("\n%s: %d checks, %d failures\n",
         (failures == 0) ? "PASS" : "FAIL", checks, failures);
  return (failures == 0) ? 0 : 1;
}
