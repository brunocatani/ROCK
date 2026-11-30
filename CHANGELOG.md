# Changelog

## Unreleased

### Added

- **Your collision follows your height.** Crouch, kneel or lie down and the player's
  collision lowers with your head, so you fit under whatever you physically fit
  under. It rises again as you stand, as far as there is room above you.

- **ROCK Hand Pose With FRIK Offsets.** With FRIK Weapon Offsets on, this new
  setting takes only the weapon's size and where it sits in your hand from a
  FRIK offset. Your firing hand keeps ROCK's wrist angle and finger pose, and
  PAPER's reload and cycle animations play on those weapons again. Off by
  default.

### Fixed

- **A weapon touching flesh thumps instead of clanking.** A held weapon laid or
  swung against a body played the same metal impact as on a wall. It now plays
  only the body's own soft thump; metal, wood, stone and armored targets sound
  as before.

- **An automatic second weapon stops its firing sound when you release the
  trigger.** A second weapon whose automatic fire uses a looping sound kept
  playing it after the burst, until the weapon was dropped.

- **Detach Either Hand off keeps the weapon in your firing hand.** After a
  two-handed hold, the firing hand's next grab press dropped the weapon, and so
  did opening both hands at once. The firing hand now never lets go: it does not
  drop the weapon or leave it on a bipod. It can still pass the firing grip to
  your other hand. A second weapon follows the same rule.

- **Weapon Release Mode applies with Auto Equip on.** Auto Equip forced every
  last release to drop the weapon, whatever the mode said. The two settings no
  longer touch each other: Auto Equip only equips, and Weapon Release Mode alone
  says what letting go does.

- **Shake Filtering holds the weapon right after a load.** Loading a save with a
  weapon in hand left the weapon swinging and sliding in the hand as you turned
  it, until a menu was opened.

- **The player's character bumper stays off.** The game can switch on an invisible
  rod a short way ahead of the player that shoves NPCs from a distance. ROCK keeps
  it off for the player; your body still stops at NPCs, and NPCs keep theirs.

- **Hinges and sliders from other mods work.** Doors and drawers the game animates
  can be taken: ROCK held them as a fixed surface instead. They stay exactly on
  their hinge or rail and follow the hand up to their own stops. The holding hand
  and arm, the cabinet and the floor no longer block them, and they are drawn
  exactly where they are while held. A slider's limit worked across its rail and a
  hinge's range was mirrored.
- **A held surface that turns keeps the hand on the same spot.**
- **A pulled object comes to the hand by the point ROCK chose.** That point drifted
  as the object turned in flight, more the longer the object.
- **For mod authors: Touch 2.0 reports the real coordinate, contact point and
  contact normal** of a body that has turned or is off its centre of mass. No
  record or table change.
- **For mod authors: NativeInteraction 2.1.** `setWeaponContactExclusionLayers`
  lets a weapon that holds a contact exclusion also pass every body on chosen
  actor layers, so a blade inside one limb is not stopped by the limbs around it.
- **Long ammunition names no longer stretch the ammo counter.** The counter
  shows the cartridge's short designation, as ammo boxes print it: "9x19mm
  Parabellum Round" shows "9x19", ".22 Winchester Magnum Rimfire" ".22 WMR",
  ".40 Smith & Wesson" ".40 S&W", ".357 Magnum" ".357 Mag".
- **FRIK's weapon adjustment shows the weapon at once.** For a weapon with no
  saved FRIK offset the adjustment opened with the weapon out of view until you
  pressed Reset. It now opens with the weapon in your hand.

### Changed

- **The Developer page is always under ROCK's page in Mods Config FO4 VR**, with the log level.
  Show Developer Pages is gone.
- **The setup wizard opens as far away and as curved as Mods Config FO4 VR's menu**, with
  its text the same size, so going between them no longer jumps. It stays upright, just
  under eye level. It needs RPS UI Framework with Framework 2.1.
- **Gunstock Centering has three choices.** Controllers, the default, keeps the
  weapon's centerline on the line through both controllers' tracking points. Hand runs
  it through the same point of your firing hand on every weapon, so it never slides in
  your hand as you move your hands, and Off keeps each weapon's own grip offset.

### Removed

- **The ROCK tab of RobCo PALM's Config**, with the menu it was in. The setup wizard
  opens from ROCK's page in Mods Config FO4 VR.

## v1.0.4

### Added

- **For mod authors: Weapon 2.1.** `setCounterPresentation` lets a mod that owns
  a weapon's ammunition take that weapon's ammo counter: its loaded and reserve
  numbers, label, chamber cartridge and colour, or hide it. It wins over chamber
  markers from other mods. Mods built for 2.0 keep working.
- **For mod authors: WeaponParts 2.1.** `setLooseItemModels` makes every loose
  reference of a misc item show an object mod's model instead of its own (a loose
  mod shows the suppressor or scope it came from, not a mod crate), and ROCK gives
  it collision built from that model, in the hand and at rest. Mods built for 2.0
  keep working.
- **For mod authors: Grab 2.2.** `requestHeldInventoryStash` puts the loose item a
  hand holds into the player's inventory the way the shoulder stash does, stash
  converters and item scripts included. `getHeldBodyTouch` reports which parts of
  your body a held object touches, with the immersive aid's mesh test.
  `requestInventoryGrab` refuses a grenade or mine with the new `FeatureDisabled`
  status while Immersive Grenades is off, so a menu mod equips it instead of
  reading ROCK's settings. Mods built for 2.0 and 2.1 keep working.
- **The ammo counter names your weapon's ammunition.** Immersive and Vanilla show
  the caliber beside the reserve rounds, with the chamber cartridge above it;
  Minimal shows it after the reserve rounds. It is drawn in the counter's own
  face, color and fade, taken from the ammo the weapon fires (".38", "10mm",
  "Fusion Cell"), and follows mods that change a weapon's caliber. It needs RPS
  UI Framework 2.0.2; with an older RPS UI the counters show no caliber.
- **Pull the trigger to play a holotape you hold.** The tape goes into your
  inventory and starts playing at once; game and terminal holotapes open in the
  Pip-Boy. Stashing a holotape at your shoulder still only stashes it.

### Changed

- **Update RobCo PALM and RPS UI Framework together with this ROCK.** RobCo PALM
  2.0.1 and older do not work with it: choosing a grenade on the wheel does
  nothing. RPS UI Framework 2.0.1 and older still list ROCK's settings pages, which
  no longer work.
- **ROCK's settings move to Mods Config FO4 VR.** ROCK's page there edits `ROCK.toml`;
  RPS UI Framework's settings menu (RobCo PALM's Config) no longer has ROCK pages.
  Its Developer page, shown with Show Developer Pages, edits `ROCK_Developer.toml`;
  `[Developer] EnableDeveloperSettings` is gone. The developer offsets are now
  `{ pos = [...] }` tables without their unit suffix, and old values carry over; the two
  scope rotations are `{ rot = [pitch, roll, yaw] }` and start again at zero.
- **The setup wizard opens from ROCK's page in Mods Config**, with its Setup Wizard button, and
  from the ROCK tab of RobCo PALM's Config.
- **For mod authors: the Configuration interface (13) is retired.** ROCK refuses it and
  logs the mod that asks; there is no replacement call.

### Fixed

- **Saved loose weapon states apply when a weapon loads with its cell.** A loose
  weapon or item whose model the game builds as the cell loads, or as it drops
  from the inventory, kept its plain look: ROCK applied saved states only to
  models set by scripts. It now applies them to every model the reference receives.
- **A loose mod handed to you shows its own model.** A mod dropped into your hand
  right after another one could show the previous mod's model: the game reused that
  reference with its old look. ROCK now replaces the stale model before the hand
  takes the item.
- **For mod authors: Grab `requestInventoryItemGrab` never takes what you wear.** Asked
  for an item identical to your equipped weapon or worn armor, it dropped the worn
  one into the hand. It now takes a spare copy, and refuses when you own only the
  worn one.

- **Guns with a laser, flashlight or glow come to the hand when pulled.** A far grab
  brings the middle of the gun's model to your palm, and a beam, dot or glow stretched
  that model metres past the gun, so the gun flew off across the room instead. The
  pull now ignores those effect parts.
- **You no longer walk through cars and fixed props from other games and mods.**
  ROCK kept the player solid only against Fallout 4's own cars, so cars converted
  from Fallout 3 and New Vegas, and fixed props a mod places on clutter layers,
  let you walk straight through them. Anything that cannot move now blocks you,
  whatever game or mod it comes from. You still pass loose objects instead of
  shoving them.

## v1.0.3

### Added

- **For mod authors: Grab 2.1, Input 2.1 and Collision 2.1.** `requestInventoryItemGrab`
  puts one item from the player's inventory into the hand you name, from the exact
  stack (`uniqueId`), for any playable item with a world model; a failed grab returns
  it to the inventory. `getWandPickReference` reports what each hand's wand points at.
  `queryWorldSurfaceTriangles` returns the collision triangles of visible surfaces
  within a radius of a point. Mods built for 2.0 keep working.

### Fixed

- **Weapons no longer vanish in the hand.** The game decided whether to draw a held
  weapon from where it was before ROCK placed it in your hand. A gun held in your off
  hand disappeared whenever your firing hand left your view, and parts of a gun could
  disappear close to your face. ROCK now updates that after the weapon reaches your
  hand.
- **Vive wands keep the game's own wand controls.** ROCK's wand binding no longer
  makes the game see Touch controllers: touching the right trackpad no longer turns
  you; click its left or right edge to turn, as without ROCK, and its centre opens
  Favorites when RobCo PALM is not installed. Clicking the left trackpad anywhere but
  its bottom edge sprints while moving; the top edge no longer opens the Pip-Boy a
  second time. A and X stay on the bottom of each trackpad, B and Y on the menu
  buttons. ROCK updates an installed copy of its wand binding at the next game start;
  restart the game once more for SteamVR to load it.
- **Pulled objects no longer fly past the hand.** An object pulled to the hand stops
  there with the hand's own motion. Without grab held it drops at the hand, where a
  grab press within a second still catches it, instead of carrying on across the
  room.
- **A held corpse no longer shakes.** Its hands, feet and head stay with its own body
  instead of shaking whenever you shake the limb you hold.

## v1.0.2

### Changed

- **Mods built for another ROCK API version no longer close the game.** ROCK refuses
  them and names each one in `ROCK.log`; the game keeps running with their ROCK
  features off. No error box appears at the main menu.
- **Developer settings:** `GrabFingerPoseMode` is removed and `WeaponGrabPoseMode`
  becomes `WeaponGrabCapsuleProbes` in `ROCK_Developer.toml`. Old values of either
  key are dropped.

### Fixed

- **Workshop mode can be entered again.** In a settlement's build area, hold B for
  3 seconds: the grenade the hold drew goes back to your inventory and Workshop mode
  opens. Elsewhere the B hold is the grenade hold as before, and the off-hand menu
  button keeps the Pip-Boy tap and the Pause hold.
- **Scopes only on real optics.** Iron sights, red dots, holographic and laser sights
  no longer get ROCK's scope view; they stay sights. A weapon gets the scope view for
  an optic named as a scope or marked as one, or one magnifying 3x or more; nothing
  under 2x gets it.
- **Scopes from weapon mods are recognized** when the mod sets the magnification
  directly instead of through a zoom record.
- **The scope view sits on the optic itself**, also when a weapon mod mounts it on its
  own attach point (such as `P-Fourx`) instead of the standard scope slot.
- `ROCK.log` lists, for every equipped weapon, whether it gets a scope, which zoom
  data and installed mods decided it, and where the view is anchored, so a scope
  report can be checked from the log.
- **Commanding companions works with a weapon drawn.** In command mode the Use button
  gives the order wherever you point, including bare ground for "move here", instead
  of reloading or raising the scope. This holds with moved `[Bindings]` too.

## v1.0.0

ROCK 1.0 reworks controls, grabbing, weapon handling, settings and performance, and
replaces the provider API.

### Added

- **Setup wizard.** Opens by itself the first time you play with this ROCK, 10 seconds
  after you are in the game with no menu, loading screen or scene in the way (on a new
  game, after the mirror), and again when an update has something new to show. It asks
  which controllers you use, sets the main choices by topic (grabbing, holding weapons,
  aiming and shooting, grenades and healing, bipod and VATS) and saves them after a
  review; "Use recommended settings" does it in one click. Open it again from the
  settings menu (RobCo PALM's Config or the RPS UI Settings holotape), ROCK page.
- **SteamVR bindings.** ROCK uses the Quest/Touch layout. On SteamVR, Index controllers
  and Vive wands on SteamVR's default binding get ROCK's binding through the wizard; a
  binding you chose in SteamVR is never replaced. Templates for Index, Vive wands and
  Steam Frame ship in `steamvr_bindings/`.
- **Remap every control.** `[ControllerInput.Left]` and `[ControllerInput.Right]` move
  each hand's buttons; `[Bindings]` gives every action (grab, fire, use, reload, scope,
  VATS, grenade, Pip-Boy, Pause, bipod, PALM) any button with a press, tap, hold or
  double tap, optionally with a second button held. A moved action still reaches the
  game and other mods as its usual button.
- **Two weapons at once.** A weapon in each hand, any combination including melee, each
  with its own trigger, reload, scope and collision. Equips go into the hand that chose
  them; the Pip-Boy marks each weapon's hand.
- **Auto Equip and Weapon Release Mode.** A loose weapon equips as your palm settles on
  its grip (or on the trigger, if you prefer); letting go keeps it equipped, keeps it
  loose in your hand, or drops it with your hand's motion (default).
- **Grabbing.** Grab Direction (palm down, HIGGS style, or along the fingers, Alyx
  style) and Far Grab Style (immediate, or lock on and flick). Pinch grabs for small
  objects. Built-in grab poses for 3,383 objects; objects without one borrow the pose
  of the most similar ones. Pulled objects follow your hand while you move.
- **Weapon handling.** Reverse grip on one-handed melee weapons (trigger), Gunstock
  mode, shake filtering presets with extra smoothing while scoped, optional use of your
  saved FRIK weapon offsets (with their scale), recoil per weapon type on the firing
  hand, and a bipod-latched weapon that stays equipped hands-free nearby.
- **Ammo counters.** One per held weapon: Minimal, Immersive or Vanilla.
- **Prompt placement.** The quick loot panel and activate prompts can follow the hand
  pointing at them or stand at the object.
- **Provider API 2.0.** 13 interfaces with headers in `include/ROCK/` and one page per
  interface in `docs/api/`, plus a migration guide for mods built on API 1.

### Changed

- **Settings moved to TOML.** `ROCK.toml` and `ROCK_Developer.toml` in
  `Mods_Config\ROCK` reload while the game runs and match the settings menu pages. On
  the first start, every option you changed in `ROCK.ini` and `ROCK_Developer.ini` is
  carried over and the INI files are deleted; options left at their old defaults take
  the new defaults.
- The right stick click opens RobCo PALM, or the game's Favorites menu when PALM is not
  installed; with Bipod Mode on, it works the bipod while the weapon touches a surface.
- `DefaultHand` in `[FiringHand]` replaces left-handed mode.

### Fixed

- No more phantom grabs: you hold the object your fingers touched, where they touched it.
- Held and pulled objects stay steady and are caught at low frame rates; released
  objects leave at your own speed plus the throw.
- Dynamic hands and held weapons stop against fixed props; dropped weapons keep their
  collision until they come to rest.
- Weapons and the support hand stay put through menus.
- Grabs on detailed weapons and objects no longer stall the frame, with fewer per-frame
  scans overall.
- The wrist Pip-Boy no longer opens when you look at it.
- The shoulder stash takes caps stashes and other loot containers.
- The game closes normally on exit, and ROCK's hooks work alongside other plugins'
  patches of the same game functions.

### Compatibility

- Requires FRIK 0.79.1 or newer with FRIK API 2.3, and RPS UI Framework, which draws
  the setup wizard, grab indicators and ammo counters. ROCK, RPS UI Framework, RobCo PALM, PAPER
  and the ROCK add-ons are released together; install them together.
- **NPC interactions moved to SCISSORS** (NPC collision, blade penetration, NPC pushing,
  corpses). Rocky mode is removed. The original SCISSORS mod does not work with ROCK 1.0.
- **Mods built for ROCK 0.92 or earlier** use provider API 1, which ROCK 1.0 does not
  serve: an error box at the main menu names each one and the game closes. Update or
  remove them. The RPS SDK is no longer used.

## v0.92.2

### Fixed

- Prevented repeated dynamic-hand resets while walking with one hand pressed
  against the other hand or an equipped weapon. Self-contact limits now account
  for shared player movement; world contact retains its stationary safety limit.
- Added sustained surface-contact observations for held loose objects, so a
  bottle resting against a surface can qualify for placement without an impact.
- Validated placement against a fresh, bounded body scan rather than historical
  grab-cache completeness. Valid static parts, such as the Timberwolf's fixed
  component, remain static while movable parts are anchored. Invalid collision
  layers and incomplete body sets remain rejected with diagnostic details.

### Added

- Grab API 1.1 exposes held-object/contact observations, one-frame placement
  requests, cancellation and completion results. Requests expire on lost renewal
  and are cancelled when their owner or required runtime state disappears.
- Input API 1.1 exposes placement-click reservation through the complete press
  and release, allowing input consumers to avoid reusing that click.
- Native placement coordinates release of grab constraints, keyframing and the
  game's position, rotation and Havok save state. Ordinary grab and pull-to-grab
  retain their existing unlock behavior; no decoration co-save registry is added.

### Feature ownership and compatibility

- Decoration activation and gesture handling belong to the optional **ROCK Pimp
  my House** add-on. ROCK has no built-in decoration mode or decoration INI key.
- Released Grab 1.0 and Input 1.0 contracts, table prefixes and Core requirements
  remain unchanged. Consumers explicitly negotiate the new minor versions.
- Builds require [RPS SDK df02e89 or newer](https://github.com/brunocatani/RPS_SDK/commit/df02e89),
  containing `ROCK/GrabV1_1.h` and `ROCK/InputV1_1.h`.

### Validation

- Release builds passed for ROCK, ROCK Pimp my House, RobCo PALM and the SDK
  examples. Fourteen targeted tests passed across those projects during
  implementation, including ABI/negotiation, placement policy and input handling.
- The moving self-contact fix and native anchoring were tested in game before
  extraction. The extracted add-on's first load and save/reload/cell-return
  persistence still require a correlated runtime test.
