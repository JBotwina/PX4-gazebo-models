# PX4-gazebo-models
Models and worlds to be used in local Fuel instances and kept up to date in [app.gazebosim.org/PX4](https://app.gazebosim.org/PX4).

## Starting GZ simulation
In addition to providing resource files for all models and worlds, this repo also contains a simulation-gazebo script that will start a world and works in conjunction with PX4.

In order for this script to work, you must have installed gz-garden beforehand. The way to do this can be found [here](https://gazebosim.org/docs/garden/install_ubuntu):

After setting up gazebo, navigate to the repo containing simulation-gazebo and script with

```shell
python simulation-gazebo
```

If you do not provide any arguments, this will download all models and worlds from the PX4-gazebo-models repo, save them to `/.simulation-gazebo` and start a default world. **In order for a model to load, you need to start PX4 as well**

The following arguments can be passed:

`--world` A string variable that names the sdf file which runs the simulation world. Default argument is "default", which links to the default world.

`--gz_partition` A string variable that sets the gazebo partition to run in (more information [here]([https://gazebosim.org/api/transport/13/envvars.html))

`--gz_ip` A string variable that sets the IP of the outgoing network interface (more information [here]([https://gazebosim.org/api/transport/13/envvars.html))

`--interactive` A boolean variable that requires the ability to run the code in interactive mode, allowing for custom paths for `--model_download_source`. If this is not set, `--model_download_source` will only download from the default Github repo.

`--model_download_source` A string variable setting the path to a directory from where models are to be imported. At the moment this can only be a local file directory or a http address. The source should end with the zipped resource file. (e.g. https://path/to/simulation/models/resource.zip)

`--model_store` A string variable setting the path to the model storage directory. This is where the zip file provided in `model_download_source` will be placed.

`--overwrite` A boolean variable providing the ability to overwrite existing directories with new data.

`--dryrun` A boolean variable that can be set when running testcases. It will not provide any interactivity and will not start Gazebo simulation.

`--headless` A boolean variable providing the ability to run in headless (server-only) mode. This is the [mode of operation in macOS](https://gazebosim.org/docs/harmonic/getstarted#macos), and is more suitable for container use.

## Sizing a multirotor's rotors: `thrust-sizing`

Every model in this repo is sized for its own mass. Give one a heavier vehicle
and it sits on the ground with the motors saturated — a 25 kg x500 reaches
0.04 m. Mass is not what sets thrust; `motorConstant` is, and it has to be
solved for.

`thrust-sizing` does that solve. You state a mass and a thrust-to-weight ratio;
it writes the rotor constants that deliver them.

```shell
./thrust-sizing generate --mass 25 --thrust_to_weight 2
./thrust-sizing patch ~/my_model --thrust_to_weight 2
```

`generate` clones the x500 and rebuilds it at your mass, scaling inertia with
mass and leaving the geometry alone. That combination was flown in SITL at
12.5× the stock mass and is indistinguishable from the stock x500 on stock PX4
gains, at every thrust-to-weight ratio from 1.2 to 3.0. It writes `<name>/`, `<name>_base/` and a runnable `launch.sh` into
`--output_dir` (default `.`).

`patch` rewrites the rotor constants of a pure-multirotor model you already
have, in place, keeping a `.bak`. Your mass and inertia are left alone, so
thrust is sized but the attitude loop is yours: a heavy vehicle on stock gains
holds heading sluggishly, yaw worst of all.

Both modes print the derived hover throttle — feed it to `MPC_THR_HOVER` — and
a disc-loading figure. The latter is the honesty check: a 25 kg x500 needs
716 N/m², where real heavy-lift multirotors run 100–200. The tool will build
it, and say plainly that no such propeller exists. This is SITL plant sizing,
not a buildable aircraft.

The following arguments can be passed:

`--mass` Total vehicle mass in kg. Required by `generate`. Optional for
`patch`, where it is only a cross-check: `patch` reads the mass the model
declares and never changes it.

`--thrust_to_weight` Thrust-to-weight ratio at full throttle. Required. Hover
throttle is derived from it, not typed — the two determine each other, but only
one of them means anything outside SITL.

`--output_dir` Where `generate` writes its model directories. Default `.`.

`--geometric` Makes `generate` scale the arms as well (lengths × mass^⅓)
rather than keeping the stock geometry. Also scales `momentConstant`, which is
a length: without that, yaw authority collapses into a slow heading wallow that
a hover test will not catch. Flies, but it is not the scaling that was verified.

`--output` Makes `patch` write to a new file instead of editing in place.

`--prop_diameter` Propeller diameter in metres, so `patch` can print the
disc-loading check. An SDF does not reliably say how big its props are, so
`patch` reports thrust per rotor only unless you supply this.

Non-multirotors are refused rather than mis-sized: sizing every rotor from
`m·g/N` assumes the rotors carry all of the weight, equally, which a wing, a
hull, or a tilted rotor all break.

[THRUST-SIZING.md](THRUST-SIZING.md) is the design note — the equations, why
the other rotor parameters are deliberately left alone, and the SITL runs the
guarantee rests on.
