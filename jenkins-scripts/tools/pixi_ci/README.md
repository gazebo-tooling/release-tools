# pixi_ci

Builds and tests one Gazebo library on a CI agent: it installs the third-party
dependencies of a `conda/envs/<env>` pixi environment, builds the Gazebo
dependencies from source (gazebodistro + colcon), then builds and tests the
library. Today it supports Windows only: the Jenkins jobs call
`jenkins-scripts/lib/colcon-default-devel-windows.bat <library>`, which
downloads pixi, creates the bootstrap environment and runs the driver. The
`jenkins-scripts/<lib>-default-devel-windows-amd64.bat` files only forward to
it, for the jobs generated before the DSL called it directly.

It runs with the Python of the `conda/config-detector` pixi environment (the
"bootstrap" environment, which has pyyaml):

```bat
"%PIXI_BOOTSTRAP_PROJECT_PATH%\.pixi\envs\default\python.exe" -u jenkins-scripts\tools\run_pixi_ci.py gz-fuel-tools
```

The argument is the library name in `jenkins-scripts/dsl/gz-collections.yaml`,
which must give the library a CI job on this platform.
`run_pixi_ci.py` puts `jenkins-scripts/tools` on `sys.path` and `pixi_ci` adds
`jenkins-scripts/dsl/tools`; no `PYTHONPATH` is set, so nothing leaks into the
builds and tests.

## Job variables

The variables are the ones `colcon-default-devel-windows.bat` used. A variable
is *set* when it is defined and not empty, as in `cmd`.

| Variable | Meaning | Default |
|---|---|---|
| `WORKSPACE` | Jenkins workspace | required |
| `VCS_DIRECTORY` | checkout of the sources under test, relative to `WORKSPACE` | the library name |
| `COLCON_PACKAGE` | colcon name without major version | from `packages.py` (`gz-fuel_tools` for `gz-fuel-tools`) |
| `COLCON_AUTO_MAJOR_VERSION` | try `COLCON_PACKAGE` + major version first | `true` |
| `COLCON_PACKAGE_EXTRA_CMAKE_ARGS` | extra CMake args for the library under test | from `packages.py` |
| `BUILD_TYPE` | CMake build type | `Release` |
| `ENABLE_TESTS` | run the tests (`TRUE`/`FALSE`, any case); the library is always built with `BUILD_TESTING=1` | `TRUE` |
| `KEEP_WORKSPACE` | when set (any value), keep `WORKSPACE\ws` before and after the build | unset |
| `CONDA_ENV_NAME` | env in `conda/envs` to use | detected from `gz-collections.yaml` for windows/amd64 |
| `GAZEBODISTRO_FILE` | gazebodistro file | `<VCS_DIRECTORY><major>.yaml` |
| `GAZEBODISTRO_BRANCH` | gazebodistro branch | `master` |
| `ghprbSourceBranch` | PR branch: a `ci_matching_branch/*` name checks out the same gazebodistro branch | unset |
| `MAX_WORKERS` | colcon `--parallel-workers`, packages built at the same time | number of CPUs, colcon's default |
| `MAX_POOL` | Ninja only: jobs in the jobserver pool; see [Ninja](#ninja) | `NUMBER_OF_PROCESSORS` |
| `CMAKE_GENERATOR` | `Ninja`, or a Visual Studio generator such as `Visual Studio 16 2019`; see [Ninja](#ninja) | the one of the pixi env: Ninja when it sets `CMAKE_GENERATOR` in `[activation.env]`, otherwise Visual Studio |
| `CMAKE_BUILD_PARALLEL_LEVEL` | Visual Studio: MSBuild `/m:N`, projects built at the same time; applies to the dependencies only when the job sets it. Ninja: `-jN` for every package, instead of the jobserver | Visual Studio: `NUMBER_OF_PROCESSORS` for the library under test. Ninja: unset |
| `GPU_SUPPORT_NEEDED` | `true`: fail unless `dxdiag` reports an NVIDIA GPU | `requirements.nvidia_gpu` in `gz-collections.yaml` |
| `REUSE_PIXI_INSTALLATION` | when set (any value), reuse the installed pixi env | unset |
| `PIXI_TMP` | pixi executable | `%PROGRAMDATA%\pixi\pixi.exe` |
| `PIXI_PROJECT_PATH` | pixi project with the Gazebo env | `%PROGRAMDATA%\pixi\project` |

`MAKE_JOBS` is not read: the Windows agents set it to 5 or 8 for every job,
more than their 4 CPUs.

The log starts with a `pixi_ci configuration` section listing the effective
values and the variables that were set.

Outputs: JUnit files in `WORKSPACE\build\test_results`, and
`PIXI_PROJECT_PATH\hooks.bat` to activate the env in a command prompt.

## Ninja

A pixi env builds with Ninja when it provides `ninja` (1.13 or newer) and
sets the generator in its manifest:

```toml
[target.win-64.activation.env]
CMAKE_GENERATOR = "Ninja"
```

The vs2019 activation only sets a Visual Studio generator when
`CMAKE_GENERATOR` is empty, and pixi gives `[activation.env]` precedence over
the activation scripts of the packages. A job overrides the env with its own
`CMAKE_GENERATOR`, for example `Visual Studio 16 2019` to go back to MSBuild.
The log prints the generator and where it comes from.

With Ninja both colcon builds pass `-G Ninja` to CMake, and the driver drops
the `CMAKE_GENERATOR_PLATFORM` and `CMAKE_GENERATOR_TOOLSET` that the vs2019
activation sets for Visual Studio.

Ninja compiles the files of every target of a package in parallel, so it
needs neither `/MP` nor `/m`. colcon still builds several packages at the
same time, each with its own ninja. To cap the jobs of all of them together
the driver creates a jobserver, a named semaphore with
`MAX_POOL - 1` tokens (`NUMBER_OF_PROCESSORS - 1` by default), and names it
in `MAKEFLAGS` (`-j --jobserver-auth=NAME`). Each
ninja runs one job without a token, so one package alone builds with
`MAX_POOL` jobs and each other package building at the same time adds one:
at most `MAX_POOL - 1 + MAX_WORKERS` jobs, 7 on a 4-CPU agent. Ninja reads only
the `--jobserver-auth` word. The bare `-j` is for colcon-cmake: without a
`-j` in `MAKEFLAGS` it puts `-jN -lN` on the command line of each ninja, and
a `-j` there makes ninja ignore the jobserver. Ninja reports `Jobserver mode detected` when it uses it. Link steps
take tokens too. When the job sets `CMAKE_BUILD_PARALLEL_LEVEL`, CMake passes
it to every ninja as `-jN` and ninja ignores the jobserver.

The dependencies are built without warnings through `_CL_=/w`, which `cl.exe`
reads after its command line: `-DCMAKE_CXX_FLAGS=-w` would drop the default
`/EHsc /GR`, and gz-cmake adds `/W2` after it. `cl.exe` prints `D9025`
(`overriding '/W2' with '/w'`) for each file of the dependencies, in a format
that the Jenkins MSBuild warnings parser does not count.

## Running it outside the CI agents

The defaults are the paths where `lib/windows_env_vars.bat` provisions pixi and
the bootstrap environment on the agents. On a developer machine, set the two
pixi variables to paths of your own, from the release-tools checkout:

```bat
:: the PIXI_VERSION of lib\windows_env_vars.bat, the one the agents download
set "PIXI_TMP=C:\tools\pixi.exe"
:: pixi_ci deletes and recreates this directory on every run
set "PIXI_PROJECT_PATH=%LOCALAPPDATA%\pixi_ci\project"
:: holds the checkout under test: %WORKSPACE%\gz-fuel-tools
set "WORKSPACE=C:\ci"

:: the bootstrap environment, as windows_library.bat installs it
mkdir "%LOCALAPPDATA%\pixi_ci\bootstrap"
copy conda\config-detector\pixi.* "%LOCALAPPDATA%\pixi_ci\bootstrap"
"%PIXI_TMP%" install --locked --manifest-path "%LOCALAPPDATA%\pixi_ci\bootstrap\pixi.toml"

"%LOCALAPPDATA%\pixi_ci\bootstrap\.pixi\envs\default\python.exe" -u jenkins-scripts\tools\run_pixi_ci.py gz-fuel-tools
```

pixi_ci does not fall back to a `pixi` found in `PATH`: the CI jobs must use
the pinned version.

## Modules

| Module | Responsibility |
|---|---|
| `__main__.py` | the job steps, in order, with `# BEGIN SECTION` markers |
| `config.py` | job variables to `JobConfig` |
| `packages.py` | libraries and GPU needs from `gz-collections.yaml` (`find_conda_libraries` in `dsl/tools`), colcon name and CMake args that differ |
| `platforms.py` | per-OS facts: pixi paths, variable expansion, OGRE paths, GPU check |
| `envs.py` | major version, env selection, `pixi install --locked`, activation with `pixi shell-hook --json` |
| `envvars.py` | merge of the activation variables, `%NAME%` expansion |
| `workspace.py` | gazebodistro, copy of the sources, colcon package name |
| `colcon.py` | colcon build and test, JUnit export |
| `jobserver.py` | the jobserver semaphore shared by the ninja processes |
| `runner.py` | subprocesses (absolute executables from the activated `PATH`), log sections |
| `fsops.py` | `rmdir /s /q` and `xcopy` equivalents |

## Tests

```bash
uv venv --python 3.10 /tmp/pixi_ci_venv
VIRTUAL_ENV=/tmp/pixi_ci_venv uv pip install pytest pyyaml
/tmp/pixi_ci_venv/bin/python -m pytest jenkins-scripts/tools/pixi_ci/tests jenkins-scripts/dsl/tools/tests
```

`tests/test_recorded_commands.py` runs the driver with a fake runner and
compares the commands it records with the ones `colcon-default-devel-windows.bat`
ran.
