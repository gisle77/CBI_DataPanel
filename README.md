# CBI / DPL Data Panel

Arduino sketch that animates R2-D2's Charge Bay Indicator (CBI) and Data Panel (DPL) from one 5 V Arduino Pro Mini. It adds serial commands, on/off switches, a battery level display and automatic detection by a Wireless Communication Board (WCB).

Current version: **2.8.1**

## Simulator

`simulator/index.html` shows how both panels look in each mode and during the `SHORT` effect, with no hardware needed. Download the file and open it in any web browser. It uses the sketch's own patterns and default speeds.

## What you need

- Arduino Pro Mini, **5 V / 16 MHz** (ATmega328P). The battery monitor settings assume 5 V, so don't use a 3.3 V board.
- CBI and DPL, each driven by a MAX72xx chip, chained CBI first, then DPL
- The **LedControl** library, from the Arduino Library Manager

## Wiring

| Pro Mini pin | Connects to |
|---|---|
| D10 | Panel data (D) |
| D11 | Panel clock (C) |
| D12 | Panel load (L) |
| D4 | CBI switch to GND (closed = CBI off), optional |
| D2 | DPL switch to GND (closed = DPL off), optional |
| A0 | Battery voltage divider |
| A7 | Leave unconnected (used to seed the random generator) |
| RXI (D0) | Serial commands in |
| TXO (D1) | Replies and WCB announcement out |

### Battery divider

**Check this before connecting a battery: more than 5 V on A0 can damage the board.** The default settings are for a 7-cell lithium-ion pack (28.93 V full), using R1 = 47k and R2 = 8.2k. Settings for a 12 V battery (R2 = 24k) are in the sketch, commented out.

The three battery LEDs go out as the voltage drops below 25.5 V (green), 23.5 V (yellow) and 20.46 V (red). They are part of the CBI, so turning the CBI off turns them off too. That is intentional.

## Installing

1. Put `CBI_DataPanel_2_0_switches.ino` in a folder named `CBI_DataPanel_2_0_switches`.
2. Open it in the Arduino IDE and install the LedControl library.
3. Select **Arduino Pro or Pro Mini**, processor **ATmega328P (5V, 16 MHz)**, and upload.
4. Open the Serial Monitor at **57600 baud** and send `INFO`. The first line shows the version.

## Serial commands

57600 baud, one command per line. Upper/lower case and spaces don't matter. `CBI_DPL_Serial_Commands.xlsx` lists every command in more detail, with example replies.

| Command | What it does |
|---|---|
| `ALLON` / `ALLOFF` | Both panels on / off |
| `CBION` / `CBIOFF` | CBI on / off |
| `DPLON` / `DPLOFF` | DPL on / off |
| `STANDBY` | Slow, calm pattern |
| `ACTIVE` | Moderate blinking |
| `FOCUS` | Fast blinking |
| `DEFAULT` | Original look, and the power-up mode |
| `SHORT` | Short-circuit effect, about 8.5 seconds; both panels are off afterwards |
| `INFO` / `STATUS` | Full report / one-line panel state |
| `SHOW COMMANDS` | List the commands |
| `REPLIES:ON` / `REPLIES:OFF` | Turn text replies on / off (saved) |
| `REBOOT` | Restart the board |

The four modes and `SHORT` turn the panels on if they were off. A closed switch always keeps its panel off.

### Speeds

Speeds are milliseconds between updates, from 20 to 60000. Lower is faster.

| Example | What it does |
|---|---|
| `CBISPEED:80` | Use 80 ms until power-off |
| `CBISPEED:40-120` | Pick a random delay between 40 and 120 ms each time |
| `setCBISPEED:80` | Same, and save it |
| `clearCBISPEED` | Remove the saved value |
| `SPEEDS` / `STORED` | Show current / saved speeds |
| `SPEEDRESET` | Back to the saved or default speeds |
| `CLEARSPEEDS` | Erase all saved speeds |

Names: `CBISPEED`, `BARGRAPHSPEED`, `BLUELEDSPEED`, `REDLEDSPEED`, `BOTTOMLEDSPEED`, `TOPBLOCKSPEED`.

A single number for `BLUELEDSPEED` means "random between 20 and that number". Use `BLUELEDSPEED:200-200` for a fixed delay.

## Using it with a WCB

The board announces itself as `CBI DataPanel 2.0` every 25 to 30 seconds using the [WDP device announcement](https://github.com/greghulette/Wireless_Communication_Board-WCB/blob/main/docs/WDP_DEVICE_ANNOUNCE.md).

1. Connect the Pro Mini's TX to the WCB's RX through a **level shifter or divider**. The Pro Mini sends 5 V and the WCB's pins are 3.3 V.
2. Connect the WCB's TX to the Pro Mini's RX for commands.
3. Set that WCB port to 57600 baud.
4. Send `REPLIES:OFF` once, so the WCB doesn't pass the panel's text replies on to other boards. The announcement still goes out.
5. After about 30 seconds, `?WDP,DA` on the WCB's USB console should list the board.

## Credits

- **CuriousMarc**: original DataPort sketch v1.0 (2013), written for Michael Erwin's DataPort
- **VAShadow**: CBI support and `CBI_DataPanel_2_0` (2014)

The full change history is at the top of the sketch.
