# Suspension Tuning

(Was Suspension Visuals until 2026-11-09; an old `suspension_visuals.ini` is moved over on first start.)

Brake disc, caliper, spacer, knuckle, coilover (rigid eyes, telescoping damper, stretching spring), lower arm and drive shaft (stub, CV joints with boots) at every wheel of the nearest vehicles, following the live suspension and spinning with the wheel. Eight Paint screen entries (Brake Caliper, Brake Disc, Suspension, Dampers, Wheel Spacer, Lug Nuts, Knuckle & Arms, Drive Shaft). Tuning > Brakes & Suspension: per axle, brake position, spacer length and size, upper/lower mount offsets, coilover top and size, lower arm pivot and mount spacing, shaft joint position; copy/paste between axles. Wheel alignment per axle: camber, toe and caster, seen on the tyres and felt in the handling. Tyre pressure in bar. Off until switched on for a car, only on your own cars, never on boats. Setups and camber reach other players who have the plugin.

Needs the pak `qxZap_SuspensionVisuals_P` (the meshes under `/Game/SuspensionVisuals/` and the Big Brake Kit rows, Brake Pads, in their own table `VehicleParts_SuspensionTuning`, listed by [DataTable Framework](https://github.com/qxZap/DataTableFramework), and the in-game panel's widgets under `/Game/QXPanel/`). Without it the pieces are plain shapes.

The pak is in this repo, unpacked: [pak/qxZap_SuspensionVisuals_P](pak/qxZap_SuspensionVisuals_P) (Arini's meshes and the
kit rows). Pack it with repak (`repak pack pak/qxZap_SuspensionVisuals_P`) and drop the `.pak` into
`MotorTown/Content/Paks`; a new pak starts disabled until it is enabled under Mods [Review] in the main menu.
[tools/brake_kits.py](tools/brake_kits.py) is the script that writes the kit rows (MoreTuning's `BrakeKits/run.py`; it
needs that repo's pipeline to run).

Settings: `Binaries\Win64\plugins\suspension_tuning.ini`, `[SuspensionTuning]` Range (60 m), MaxVehicles (8), BrakeInset (0.25). The per-car setup and paint are stored on the car (packed colour entries QXS<axle><A-F>, QX_*) and in this ini, which restores them when the game drops entries it does not know.

## Install

Needs [Plugin Loader](https://github.com/qxZap/mt-plugin-loader) (`version.dll`) in
`MotorTown\Binaries\Win64\`. Put `mt_plugin_SuspensionTuning.dll` in `MotorTown\Binaries\Win64\plugins\`.

Works on Motor Town 0.7.21.

## Build

`build.bat` (MSVC 2022, x64) writes `out\mt_plugin_SuspensionTuning.dll`.
