# Nintendo DS for MiSTer

A port of [openfpga-NintendoDS](https://github.com/GuardianSoul/openfpga-NintendoDS) by GuardianSoul.


## Setting up

Any MiSTer with a 32 MB SDRAM module or larger. Put these into `games/NDS`:

| File | What it is |
| --- | --- |
| `*.nds` | games |
| `boot0.rom` | DS ARM9 BIOS, 4 KB (optional) |
| `boot1.rom` | DS ARM7 BIOS, 16 KB (optional) |
| `boot2.rom` | font for DSi games, comes with the core (needed by some of them) |
| `boot1.vhd` | Image for BIOS settings storage, 256 KB blank file (optional) |

The built-in BIOS needs no files. *System → BIOS* on *Auto* uses the BIOS files if present. Choose *Built-in* to use the open source BIOS even with files. The choice takes effect on reset. Changing *Boot To* resets the DS.

Encrypted and decrypted dumps both work.

DSi games that were sold as downloads (DSiWare) are picked like the others. They need a 64 MB SDRAM module or larger. Games that need the camera don't work.

Games up to 466 MB load directly. Full 512 MB files, such as Pokémon Black 2 and White 2, take about five minutes; a trimmed copy loads at once.

## Save states

Pick a *State Slot* on the main page, then *Save State* or *Load State*. On the keyboard, F1 to F4 load slots 1 to 4. Hold Alt with the same keys to save.

## Display Options

| Setting | Choices |
| --- | --- |
| Screen Layout | Side by Side, Stacked, Single, or HDMI+Analog for one screen on each output |
| Screen Sizes | Equal or Large + Small |
| Primary Screen | Top or Bottom. Picks the first, large or single screen, or the one on HDMI |
| Screen Gap | None, or 8 to 96 pixels between the screens |
| Screen Rotation | None, Left or Right for games played with the DS held like a book. D-pad and cursor turn too, unless *Rotate Controls* is off |

On a CRT use *Single* so one screen fills the picture in its right shape. *Side by Side* fits both on the CRT, but narrow. With Direct Video off, *HDMI+Analog* gives each display its own screen. The other layouts, rotation and the gap work on HDMI and on analog video with `vga_scaler=1`.

With `direct_video=1`, *Direct Video Target* starts on *CRT* for native 15 kHz video. For a 31 kHz external scaler on the HDMI port, choose *Scaler*. This turns off the native analog output. The external scaler handles scaling and effects. On the RetroTINK-4K leave *Auto-Decimate* on *Infoframe* and *Auto-Crop* on, as the number of clocks per pixel depends on the layout.

*Scaler* keeps its own layout and starts with both screens side by side. Pick *Both* or *Single* under *Screens*. With both screens, choose one of *Stacked*, *Large + Small* or *Screen Rotation* at a time so every pixel fits in 480 lines. The other choices grey out. All gaps up to 96 pixels fit. If saved settings combine these choices, rotation takes priority, then stacking. A single screen can always turn.

If the picture on a RetroTINK-4K narrows when the MiSTer menu opens, add `spd_quirk=2` under `[NDS]` in `MiSTer.ini` and reload the core. This keeps the DV1 picture information and stops the menu opening or closing from changing it.

## Controls

The DS's buttons are mapped as usual, and the left stick is a second D-pad. Move the cursor on the bottom screen with the right stick or a mouse, and touch with a mouse button or the Touch button. *Touch Controls → Touch Stick* swaps the two sticks. With *Return to Center* the cursor follows the stick's position and goes back to the middle when you let go. *Stick Range* sets how far it goes.

| Button | Does |
| --- | --- |
| Touch | puts the pen down. While locked, hold to lift the pen and let go to put it down again |
| Modifier + Touch | locks the pen down or releases it |
| Swap / Peek | Tap to swap the screens, show the other one or make it large. Hold to switch only until you let go. |
| Toggle Single Screen | switches between one screen and the chosen layout. With *Single* it switches to *Side by Side* |
| Modifier + D-pad | moves the cursor |
| Modifier + A | touches |
| Modifier + B | blows into the microphone |
| Modifier + X | closes the lid while held. *Lid* on the main page keeps it closed |
| Modifier + Y, Modifier + Select | Swap / Peek, Toggle Single Screen |

With Touch Lock the cursor shows in red for a second, then stays hidden as you aim. Hold Touch to see the cursor and move the pen without dragging. The pen still moves even when only the top screen is shown. Resetting the DS, loading a game or restoring a state clears the lock.

## GBA slot

Some DS games look for a GBA game in the second slot. Use *System → Load GBA Game*, pick its save if needed, then reset. Pokémon games can move Pokémon out of a GBA save. Use the GBA core to play GBA games. With no GBA game picked, the slot holds a Rumble Pak for the games that support it.
