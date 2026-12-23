# WPA research build: WM request table finder

Log-only change for issue #628. Nothing in the game is patched. On boot, nds-bootstrap finds the ARM7 table that
dispatches WM (wireless) API calls and writes its location to the log.

Changed files:
- `retail/bootloaderi/source/arm7/find_wifi_arm7.c` (new): `findWmRequestFuncTable`
- `retail/bootloaderi/include/find.h`: declarations
- `retail/bootloaderi/source/arm7/patch_arm7.c`: `logWmRequestFuncTable`, called at the end of `patchCardNdsArm7`

## Expected result for Animal Crossing: Wild World (ADME, USA Rev 1)

Checked offline against the ARM7 binary of a dump with SHA-1 `77fde3e30e1e6068395d1f96ea63be569b61c351`:

| | Value |
|---|---|
| Table offset in the ARM7 binary | `0x282EC` (log shows `0x02380000 + 0x282EC` = `0x023A82EC` if loaded unmoved) |
| WM API count | `0x2C` (44) |
| `WMSP_StartConnectEx` (0x0C) | `0x060043B8` |
| `WMSP_SetDCFData` (0x12) | `0x06005690` |
| `WMSP_SetWEPKeyEx` (0x27) | `0x060058B0` |

Also checked against the wireless code assembled from the pokediamond and pokeheartgold decomps (46 APIs each).

## Building

The build has to run from a path without spaces. CI uses the `devkitpro/devkitarm:20241104` image (libnds 1.8.x);
current libnds 2.x has not been tried.

With Docker:

```bash
docker run --rm -v "$PWD":/src -w /src devkitpro/devkitarm:20241104 make -C retail nightly
```

Output: `retail/bin/nds-bootstrap-nightly.nds`.

## Testing on a DSi or 3DS

1. Back up `sd:/_nds/nds-bootstrap-nightly.nds`, then copy the new build over it (TWiLight Menu++ nightly setting),
   or over `nds-bootstrap-release.nds` if you use release.
2. In `sd:/_nds/nds-bootstrap.ini`, under `[NDS-BOOTSTRAP]`, set `LOGGING = 1`.
3. Boot Wild World in DS mode. It doesn't need to go online.
4. Open `sd:/NDSBTSRP.LOG` and look for `findWmRequestFuncTableOffset:`. It should say `WM request func table found`,
   followed by the values above.
5. Set `LOGGING = 0` again and restore the backup when done.

## DSi-mode WiFi probe (driver step 1)

`retail/bootloaderi/source/arm7/twl_wifi_probe.c`, called from `main.arm7.c` just before the switch to old NDS-WiFi
mode. With `LOGGING = 1` it always runs and also tests joining the network; otherwise it only looks for the saved
network, and only if the game can use it. It selects the Atheros chip, brings up SDIO with CMD5/CMD3/CMD7, enables function 1
and logs the SDIO revision, manufacturer ID, chip ID and the host-interest "firmware uploaded" word. Then it restores
the GPIO, SCFG_WL and LED state. Based on DSiWifi (MIT, `dsiwifi_license.txt`), with timeouts on every wait.

## Roadmap

Each step ends with something checkable in `NDSBTSRP.LOG` on hardware.

1. **Probe** (this build): chip answers over SDIO in DSi mode on DSi and 3DS.
2. **BMI**: reset into the Atheros bootloader and read the BMI target version over the mailbox (CMD53 block
   transfers). Then restore the chip, and check that the game's own WiFi still works afterwards.
3. **Firmware and WMI**: upload/start firmware (step 1's "Firmware uploaded" value shows whether the system
   left firmware running), wait for WMI ready, and read the MAC address.
4. **Scan**: run a WMI scan and log the SSIDs and security types. That shows WPA2 networks are visible.
5. **Connect, WPA2**: load the network from DSi connection slots 4–6. Then PMK from passphrase (PBKDF2-SHA1),
   EAPOL four-way handshake (PRF, MIC, AES key unwrap of the GTK) and installing the keys with WMI. The chip does
   CCMP itself. The crypto can be checked against the IEEE 802.11i test vectors on a computer.
6. **Run during the game**: the driver (`twl_wifi.c`) runs a frame at a time in the in-game ARM7 engine. It joins the
   game at `WMSP_WlRequest`, the one function that sends commands to the old radio's driver (`wm_bridge.c`), so the
   game's own wireless manager keeps its callbacks and state, and local wireless still uses the old radio. The saved
   network is added to scan results as an open one. The game must also see a valid connection: DS games won't
   continue without one of connection slots 1-3 filled, so reads of those settings get a virtual slot 1
   (`wfc_slot.c`) and the real flash is left alone.
   At launch, `twl_wifi_setup.c` looks for the saved network, then points the game at the engine. It leaves the game
   alone if the network isn't found or anything about the game isn't recognized. The driver's buffers are where the
   DLDI driver goes when the game or save is on a flashcard (`TWL_WIFI_DATA_LOCATION`), so DSi-mode WiFi is off
   then. If the real slot 1 was never set up, the WFC user ID the game makes is kept in its patch offset cache file. Games clear every slot when the others
   were never set up, so the network is put back a second after the last write. IP and DNS settings come from the saved
   network. If that has no DNS server set, the one in the real slot 1 is used. Games erase a slot whose addresses they
   can't use, such as an IP address without a gateway, so those are changed to automatic. A 3DS leaves all of them
   blank, even with a DNS server set in its settings, so `WFC_DNS` in `nds-bootstrap.ini` comes first.
   On a 3DS, the launch part joins a WPA2 network and gets its data through. The in-game part is checked on a computer
   with the wireless code of five games.
7. **Wild World online**: DWC gets an IP and reaches the server (e.g. Wiimmfi), using the game's own TCP/IP stack
   on top of the replaced data path.
   Checked on a computer: the game's own code joins, gets an address, passes the connection test and makes an account
   on a simulated network, also with lost packets, a dropped connection and a wrong password. It also opens the town
   to friends, over HTTPS, with the friend server and matchmaking. A real server isn't checked, and none of this has
   run on a console yet.

   On a 3DS the game gets online in its connection test (December 2026). On a network with a lot of multicast and
   broadcast traffic it could lose the router's DHCP answer, which it reports as error 52000, so `wm_bridge.c` leaves
   out what no DS game uses. After leaving the network, eight 16-bit counters are saved at `0x1D0` in the game's patch
   offset cache file: joins, failed joins, drops by the router, packets sent, not sent, received, passed on to the
   game, and no room in the game.

## Other games

Nothing is looked up by game. `find_wifi_arm7.c` recognizes what the SDK's code does, in every SDK version checked:

| Wireless code from | Launch, scan, connect, data, reset | Connection slot | Whole game online |
|---|---|---|---|
| Animal Crossing: Wild World (2005) | yes | yes | yes |
| Pokémon Diamond (2006) | yes | yes | no |
| Sonic Rush Adventure (2007) | yes | yes | no |
| Pokémon HeartGold (2009) | yes | yes | no |
| Pokémon Mystery Dungeon: Explorers of Sky (2009) | yes | yes | no |

These are computer tests. The last four use wireless code rebuilt from their decompilation projects, with stand-ins for
some of the system functions, not a retail ROM.

Not checked: games with a Thumb ARM7 binary, and DSi-enhanced games running in DS mode. If a game isn't recognized it is
left as it was, and with `LOGGING = 1` the log says `DSi-mode WiFi for this game : 00000000`.
