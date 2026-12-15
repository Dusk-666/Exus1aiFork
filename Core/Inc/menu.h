/* -----------------------------------------------------------------------------
 * menu.h - the on-car editor for the map parameters.  HAL-free by design.
 *
 * Input : key events (buttons.h).  Output: eight 21-character lines plus an
 *         action.  Whoever owns the panel decides how to push those lines; this
 *         file never touches I2C, so tools/host_tests drives it with synthetic
 *         key presses and compares the text.
 *
 * The eight lines are fixed by the SSD1306 layout: row 0 = title, rows 1..5 =
 * a five-item window over the fields, row 6 = the selected field's hint or the
 * last validation error, row 7 = the key legend.  The window scrolls, so adding
 * a field later costs nothing here.
 * -------------------------------------------------------------------------- */

#ifndef MENU_H
#define MENU_H

#include <stdint.h>

#include "buttons.h"
#include "ui_config.h"

#define MENU_LINES      8U
#define MENU_LINE_LEN  21U
#define MENU_WINDOW     5U   /* field rows 1..5 */

typedef enum
{
  MENU_ITEM_PRESET = 0,
  MENU_ITEM_COLS,
  MENU_ITEM_ROWS,
  MENU_ITEM_CELL,
  MENU_ITEM_START,
  MENU_ITEM_HEADING,
  MENU_ITEM_GOAL,
  MENU_ITEM_COUNT
} menu_item_t;

typedef enum
{
  MENU_ACTION_NONE = 0,
  MENU_ACTION_SAVE_START,   /* the config validated: persist it (since
                             * 2026-12-06 the firmware no longer starts a run
                             * here; OK on the status page does) */
  MENU_ACTION_CANCEL        /* leave without touching the stored config */
} menu_action_t;

typedef struct
{
  ui_config_t cfg;          /* working copy, committed only on OK        */
  uint8_t     item;         /* selected field                            */
  uint8_t     top;          /* first field visible in the window         */
  int8_t      error;        /* last validation result (0 = ok)           */
  uint8_t     action;       /* menu_action_t, consumed by the caller     */
  char        line[MENU_LINES][MENU_LINE_LEN + 1U];
} menu_t;

/* Start editing a copy of `cfg`.  Nothing is written back until the caller
 * commits the working copy (menu_take_action == SAVE_START). */
void menu_init(menu_t *m, const ui_config_t *cfg);

/* One key event.  Safe to call with any value; unknown combinations are
 * ignored rather than treated as a command. */
void menu_key(menu_t *m, btn_id_t key, uint8_t ev);

/* Fill m->line[0..7] from the current state. */
void menu_render(menu_t *m);

/* Which line carries the cursor (1..5), or 0xFF when the selection is scrolled
 * out of view.  Lets the display code invert exactly one row. */
uint8_t menu_cursor_row(const menu_t *m);

/* Read and clear the pending action. */
uint8_t menu_take_action(menu_t *m);

/* Name of a field, for logs and tests. */
const char *menu_item_name(uint8_t item);

typedef enum
{
  PANEL_START, PANEL_GOAL, PANEL_HEADING, PANEL_IMU, PANEL_GO, PANEL_RETURN,
  PANEL_MORE, PANEL_COUNT
} panel_item_t;

typedef struct
{
  panel_item_t item;
  uint8_t editing;
  uint8_t more;
  uint8_t option;
} panel_t;

void panel_render(const panel_t *panel, menu_t *menu, uint8_t imu, uint8_t escape,
                  const char *notice);
void panel_move(panel_t *panel, btn_id_t key);

#endif /* MENU_H */
