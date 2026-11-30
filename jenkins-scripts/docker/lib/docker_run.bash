# TODO: run inside docker as a normal user and replace the sudo calls
# This are usually for debbuilders
export PACKAGE_DIR="${WORKSPACE}/pkgs"
export docker_cmd="docker"

# Do not delete packages from the scripts since some of them can be
# run twice from the same jenkins job and generate different pkgs
# If you want to do it, better do it from the DSL jenkins configuration
mkdir -p ${PACKAGE_DIR}

# This are usually for continous integration jobs
sudo rm -fr ${WORKSPACE}/build
mkdir -p ${WORKSPACE}/build

[[ -z ${DOCKER_DO_NOT_CACHE} ]] && DOCKER_DO_NOT_CACHE=false

# Remove intermediate containers even if the build is not successful
if $DOCKER_DO_NOT_CACHE; then
  _DOCKER_BUILD_EXTRA_ARGS="--force-rm=true"
fi

USERID=$(id -u)
USER=$(whoami)

# Every build runs on an agent of its own architecture, so the base image
# resolves to the right platform on its own and docker needs no --platform.
# Guard the assumption: without --platform a mismatch here would not fail, it
# would silently produce packages built for the architecture of the agent.
# i386 is the exception, it runs natively on amd64 from an i386 base image.
HOST_ARCH=$(dpkg --print-architecture)
if [[ ${ARCH} != 'i386' && ${ARCH} != ${HOST_ARCH} ]]; then
  echo "ARCH is '${ARCH}' but this agent is '${HOST_ARCH}'."
  echo "Re-run the job using JENKINS_NODE_TAG=linux-${ARCH}."
  exit 1
fi

sudo docker build ${_DOCKER_BUILD_EXTRA_ARGS} \
                  --build-arg GID=$(id -g $USER) \
                  --build-arg USERID=$USERID \
                  --build-arg USER=$USER \
                  --tag ${DOCKER_TAG} .

stop_stopwatch CREATE_TESTING_ENVIROMENT

echo '# BEGIN SECTION: see build.sh script'
cat build.sh
echo '# END SECTION'

# Build containers run without --privileged and without the docker socket.
# GPU jobs get the card through the options below: the nvidia runtime (or
# the legacy nvidia-docker wrapper) for NVIDIA cards, and --device /dev/dri
# plus the groups that own its nodes for the rest.
if $USE_GPU_DOCKER; then
  EXTRA_PARAMS_STR="-e DISPLAY=$DISPLAY \
                    -v /sys:/sys:ro         \
                    -v /tmp/.X11-unix:/tmp/.X11-unix:rw"

  if [[ $GRAPHIC_CARD_NAME == "Nvidia" ]]; then
    # The nvidia runtime injects /dev/nvidia* and, since the image requests
    # the graphics capability, the /dev/dri nodes of the card.
    case ${NVIDIA_DOCKER_DRIVER} in
      'nvidia-container-toolkit' | 'nvidia-docker2')
        export EXTRA_PARAMS_STR="${EXTRA_PARAMS_STR} --runtime=nvidia"
      ;;
      'nvidia-docker')
        export docker_cmd="nvidia-docker"
      ;;
      *)
        echo "No docker-nvidia support was detected but an Nvidia card is detected"
        echo "Probably a problem in the provisioning of the agent"
        exit 1
    esac
  else
    # Other cards need /dev/dri passed in, plus the groups that own its nodes
    # since the container user is not a member of the host video/render
    # groups. Without a render node the build would silently fall back to
    # software rendering.
    if ! compgen -G '/dev/dri/renderD*' > /dev/null; then
      echo "GPU support needed (${GRAPHIC_CARD_NAME}) but there is no /dev/dri/renderD* node"
      exit 1
    fi
    EXTRA_PARAMS_STR="${EXTRA_PARAMS_STR} --device /dev/dri"
    # Not in a pipeline, so that set -e stops the script if find fails
    dri_gids=$(find /dev/dri -maxdepth 1 -type c ! -gid 0 -printf '%G\n')
    for dri_gid in $(sort -u <<< "${dri_gids}"); do
      EXTRA_PARAMS_STR="${EXTRA_PARAMS_STR} --group-add ${dri_gid}"
    done
  fi
fi

if $ENABLE_CCACHE; then
  EXTRA_PARAMS_STR="$EXTRA_PARAMS_STR \
                    -v ${CCACHE_DIR}:${CCACHE_DIR}:rw"
fi

DEVICE_SND=""
if [[ -d /dev/snd ]]; then
    DEVICE_SND="--device /dev/snd"
fi

# GPU builds share the X server of the agent. Record it before the build and
# check it again when the script exits, also when the build fails.
if $USE_GPU_DOCKER; then
  . ${SCRIPT_DIR}/lib/x_server_diagnostics.bash
  x_server_diagnostics_before
  trap x_server_diagnostics_after EXIT
fi

# DOCKER_FIX is for workaround https://github.com/docker/docker/issues/14203
sudo ${docker_cmd} run $EXTRA_PARAMS_STR  \
            -e DOCKER_FIX=''  \
            -e WORKSPACE=${WORKSPACE} \
            -e TERM=xterm-256color \
            -v ${WORKSPACE}:${WORKSPACE} \
            -v /dev/log:/dev/log:ro \
            -v /run/log:/run/log:ro \
            -v /sys/fs/cgroup:/sys/fs/cgroup:ro \
            ${DEVICE_SND} \
            --tty \
            --rm \
            ${DOCKER_TAG} \
            /bin/bash build.sh

# Export results out of build directory, to WORKSPACE
for d in $(find ${WORKSPACE}/build -maxdepth 1 -name '*_results' -type d); do
    sudo mv ${d} ${WORKSPACE}/
done

if [[ -z ${KEEP_WORKSPACE} ]]; then
    # Clean the whole build directory
    sudo rm -fr ${WORKSPACE}/build
    # Mimic old layout of exported test results
    mkdir ${WORKSPACE}/build
    # maxdepth is need to avoid problems finding build directories with
    # _results in the name
    for d in $(find ${WORKSPACE} -maxdepth 1 -name '*_results' -type d); do
       sudo mv ${d} ${WORKSPACE}/build/
    done
fi
