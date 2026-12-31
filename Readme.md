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

DSi games that were sold as downloads (DSiWare) are picked like the others. They need a 64 MB SDRAM module or larger. Save states don't work with them, nor do games that need the camera.

Games up to 472 MB load directly. Full 512 MB files, such as Pokémon Black 2 and White 2, take about five minutes; a trimmed copy loads at once.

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

On a CRT use *Single* so one screen fills the picture in its right shape. With a second display on HDMI, *HDMI+Analog* gives each its own screen. *Side by Side* fits both on the CRT, but narrow. The other layouts, rotation and the gap need HDMI or analog video with `vga_scaler=1`. Otherwise the analog output shows both screens side by side.

## Controls

The DS's buttons are mapped as usual, and the left stick is a second D-pad. Move the cursor on the bottom screen with the right stick or a mouse, and touch with a mouse button or the Touch button. *Touch Controls → Touch Stick* swaps the two sticks. With *Return to Center* the cursor follows the stick's position and goes back to the middle when you let go. *Stick Range* sets how far it goes.

| Button | Does |
| --- | --- |
| Touch | puts the pen down |
| Swap / Peek | Tap to swap the screens, show the other one or make it large. Hold to switch only until you let go. |
| Cycle Layout | steps through 14 views, starting at the chosen layout. Release and press again for the next view |
| Modifier + D-pad | moves the cursor |
| Modifier + A | touches |
| Modifier + B | blows into the microphone |
| Modifier + X | closes the lid while held. *Lid* on the main page keeps it closed |
| Modifier + Y, Modifier + Select | Swap / Peek, Cycle Layout |

Each layout shows the chosen primary screen first, then the other one. Cycle through equal screens side by side and stacked, the same two layouts with a large screen, both with the large screen on the other side, then one screen at a time. Changing *Screen Layout*, *Screen Sizes* or *Primary Screen* in the menu starts there again.

With *HDMI+Analog*, *Cycle Layout* switches between a different screen on each display and the same screen on both.

## GBA slot

Some DS games look for a GBA game in the second slot. Use *System → Load GBA Game*, pick its save if needed, then reset. Pokémon games can move Pokémon out of a GBA save. Use the GBA core to play GBA games. With no GBA game picked, the slot holds a Rumble Pak for the games that support it.
