# How ROCK behaves

What ROCK does at runtime, for anyone changing it. A change that alters one of these behaviours updates this page in the same commit. `AGENTS.md` holds the rules for working on the code; this page describes the result those rules protect.

## Grabbing, pulling and holding

- A pull or forced arrival of a loose object seats from, per hand: the player's saved offset, a provider default pose, ROCK's built-in pose, the library pose, then the dynamic seat. Fixed poses (immersive aids, grenades) seat every grab and replace the pinch, except a second hand joining a held grenade.
- A pulled object flies to the live hand, leading its measured motion, until it arrives or stops closing in (`grab/PullFlightPolicy.h`); letting go of grab never ends a flight. Grab held at arrival, or held within the catch window while the pulled point is in reach, catches it as a pull catch, which seats.
- A saved offset of an object whose bodies move against each other (ragdolls, tongs) is relative to the grabbed body and applies only to that body.
- A close grab holds the object where the hand found it only when a finger probe touches the visual mesh or the mesh crosses the thumb-index line; otherwise the object comes to the hand like a pull. A body (limb, corpse) never comes to the hand; the hold closes the gap, and the drawn hand glides onto the held point over `GrabHandLerpTimeMin` to `GrabHandLerpTimeMax`, however short the way (`bodyGlideConfig`).
- Once that contact exists a grab always places the object, ending in the palm, or for a pinch where thumb and finger found it.
- The held point is always a mesh point or an authored weapon seat, never native collision's centre of mass.
- Two hands on one loose object aim it along the line between their grips, except under 6 game units apart on a non-weapon, where tremor exceeds the distance.
- A live NPC's limb keeps its own body: the hold is a reduced-force point and the limb may lag the hand.

## Buttons

- `[Controls]` maps the physical buttons to one logical button set, which everything in ROCK reads. `[Bindings]` then presents a moved function as a tagged press of its home button.
- The A, B and left Y splits time with the Scope, Grenade and Pause durations, bound or not.

## SteamVR binding

When the setup wizard finishes (for the controllers the player chose there, otherwise the detected ones while `OfferSteamVRBinding` is on), ROCK sets Fallout 4 VR's binding for Index or Vive controllers through `IVRSettings`, only over SteamVR's default binding and never under OpenComposite. It never replaces a binding the player chose or edits SteamVR's files.

## Saved game data

The co-save `ROCK`, record `HNDS` version 2 (`weapon/equip/WeaponHandSave.cpp`), holds each equipped weapon's hand and each hand's melee reverse grip. Its weapons are saved by plugin and local ID (RPS Framework's `RPS/Runtime/SavedForm.h`), so light plugins and load-order changes survive a load. Version 1 (raw form IDs) is still read.

## Settings

- Mods Config FO4 VR shows ROCK's settings from `spec.json`. It writes `ROCK.toml` in place on Save and ROCK's file watcher reloads it.
- Before the Save, each change of a `live` setting reaches ROCK's client as a preview value in `RockConfig`, laid over the files' values at the next `FrameBegin` and ended by its Discard, the Save or the menu closing. The Controls page, Immersive Scopes and Immersive Grenades apply on Save only.
- The Developer page, always under ROCK's page, holds the log level and edits `ROCK_Developer.toml`.
- Old `ROCK.ini` files migrate once, only when `ROCK.toml` is missing, through `src/config/LegacyIniMigrationTable.inl`, and are deleted only after the TOML files read back.
- A renamed TOML key has a row in `kRenamedKeys` (`src/config/RockSettings.cpp`), which carries its value to the new key at startup, and the INI rows that targeted it follow the new name. A value whose form changed has a conversion in `kConversions`, there: it turns old `[Bindings]` strings and the retired hold times into binding tables.
