#!/bin/bash -x

# Useful scripting variables:

# ABI_JOB_SOFTWARE_NAME: (mandatory) directory name to access the software
# ABI_JOB_PRECHECKER_HOOK (optional) code to run before checking
# ABI_JOB_POSTCHECKER_HOOK (optional) code to run after checking
# ABI_JOB_REPOS: OSRF repositories to use
# ABI_JOB_PKG_DEPENDENCIES: (optional) list (space separated) of pkg dependencies
# ABI_JOB_PKG_DEPENDENCIES_VAR_NAME: (option) variable in archive to get dependencies from
# ABI_JOB_CMAKE_PARAMS: (option) cmake parameters to be pased to cmake configuration
# ABI_JOB_BASE_REPO: (mandatory) upstream repository URL that DEST_BRANCH is
#                    always fetched from

# Jenkins variables:
# DEST_BRANCH: base branch, fetched from ABI_JOB_BASE_REPO
# SRC_BRANCH: branch in SRC_REPO, merged into DEST_BRANCH for the comparison
# SRC_REPO

set -e

if [[ -z "${ABI_JOB_BASE_REPO}" ]]; then
  echo "ABI_JOB_BASE_REPO not set!"
  exit 1
fi

echo '# BEGIN SECTION: setup the testing enviroment'
# Define the name to be used in docker
DOCKER_JOB_NAME="abi_job"
. ${SCRIPT_DIR}/lib/boilerplate_prepare.sh
. ${SCRIPT_DIR}/lib/_common_scripts.bash
echo '# END SECTION'

# Could be empty, just fine
if [[ "${ABI_JOB_PKG_DEPENDENCIES_VAR_NAME}" != "" ]]; then
  eval ABI_JOB_PKG_DEPENDENCIES="\$${ABI_JOB_PKG_DEPENDENCIES_VAR_NAME} ${ABI_JOB_PKG_DEPENDENCIES}"
fi

cat > build.sh << DELIM
$(generate_buildsh_header)

if [ `expr length "${ABI_JOB_PRECHECKER_HOOK} "` -gt 1 ]; then
echo '# BEGIN SECTION: running pre ABI hook'
${ABI_JOB_PREABI_HOOK}
echo '# END SECTION'
fi

echo '# BEGIN SECTION: fetch ${DEST_BRANCH} from ${ABI_JOB_BASE_REPO} and ${SRC_BRANCH} from ${SRC_REPO}'
# Both branches build in the checkout of the workspace, with the paths of the
# branch CI builds: the compiler cache only matches compiles of the same paths
cd $WORKSPACE/${ABI_JOB_SOFTWARE_NAME}
# The base branch always comes from the upstream repository, whatever the
# workspace clone points to. Fetched by URL: the workspace keeps the checkout
# for the next build, and a remote added here would already exist there.
git fetch ${ABI_JOB_BASE_REPO} +refs/heads/${DEST_BRANCH}:refs/remotes/base_repo/${DEST_BRANCH}
git fetch ${SRC_REPO} +refs/heads/${SRC_BRANCH}:refs/remotes/source_repo/${SRC_BRANCH}
# Resolve both commits once so the two builds share the same base commit even
# if the branch moves while the job runs
BASE_COMMIT=\$(git rev-parse base_repo/${DEST_BRANCH})
SOURCE_COMMIT=\$(git rev-parse source_repo/${SRC_BRANCH})
echo "Base:   ${ABI_JOB_BASE_REPO} ${DEST_BRANCH} \${BASE_COMMIT}"
echo "Source: ${SRC_REPO} ${SRC_BRANCH} \${SOURCE_COMMIT}"
# The source side is what merging the pull request produces: the source branch
# merged on top of the base commit. A source branch that is behind its base
# would otherwise report the newer base changes as removed symbols. Merge
# before building anything so a conflict fails the job right away.
git checkout --detach \${BASE_COMMIT}
if ! git -c user.name='ABI checker' -c user.email='abichecker@localhost' \\
       merge --no-ff --no-edit \${SOURCE_COMMIT}; then
  echo "${SRC_REPO} ${SRC_BRANCH} does not merge cleanly into ${DEST_BRANCH}: resolve the conflicts first"
  exit 1
fi
MERGE_COMMIT=\$(git rev-parse HEAD)
echo "Merged: \${MERGE_COMMIT}"
echo '# END SECTION'

echo '# BEGIN SECTION: compile and install branch: ${DEST_BRANCH}'
cd $WORKSPACE/${ABI_JOB_SOFTWARE_NAME}
git checkout --detach \${BASE_COMMIT}
# Install dependencies again in case packages.apt files are changed
sudo apt install -y \$(sort -u \$(find .github/ci -iname 'packages-'$DISTRO'.apt' -o -iname 'packages.apt') | tr '\n' ' ')
# Normal cmake routine for ${ABI_JOB_SOFTWARE_NAME}
rm -rf $WORKSPACE/build
mkdir -p $WORKSPACE/build
cd $WORKSPACE/build
cmake ${ABI_JOB_CMAKE_PARAMS} \\
  -DBUILD_TESTING=OFF \\
  -DCMAKE_INSTALL_PREFIX=/usr/local/destination_branch \\
  $WORKSPACE/${ABI_JOB_SOFTWARE_NAME}
make -j${MAKE_JOBS}
sudo make install
echo '# END SECTION'

echo '# BEGIN SECTION: compile and install branch: ${SRC_BRANCH} merged into ${DEST_BRANCH}'
# Reusing the same building and source directory to save bandwith and
# compilation time.
cd $WORKSPACE/${ABI_JOB_SOFTWARE_NAME}
git checkout --detach \${MERGE_COMMIT}
# Install dependencies again in case packages.apt files are changed
sudo apt install -y \$(sort -u \$(find .github/ci -iname 'packages-'$DISTRO'.apt' -o -iname 'packages.apt') | tr '\n' ' ')
# Normal cmake routine for ${ABI_JOB_SOFTWARE_NAME}
rm -rf $WORKSPACE/build
mkdir -p $WORKSPACE/build
cd $WORKSPACE/build
cmake ${ABI_JOB_CMAKE_PARAMS} \\
  -DBUILD_TESTING=OFF \\
  -DCMAKE_INSTALL_PREFIX=/usr/local/source_branch \\
  $WORKSPACE/${ABI_JOB_SOFTWARE_NAME}
make -j${MAKE_JOBS}
sudo make install
echo '# END SECTION'

echo '# BEGIN SECTION: compare the ABIs with abidiff'
# Debug info (gz-cmake builds RelWithDebInfo by default) holds the types the
# libraries use, so no header parsing and no compiler flags to guess.
# The work dir lives in the build dir: created empty for the second build,
# removed after the run.
ABI_WORK=$WORKSPACE/build/abi_work
REPORTS_DIR=$WORKSPACE/reports
mkdir -p \${ABI_WORK} \${REPORTS_DIR}
abidiff --version
for pair in base:destination_branch pr:source_branch; do
  (cd /usr/local/\${pair#*:}/include && find . -type f | sed 's:^\./::' | sort) > \${ABI_WORK}/\${pair%%:*}.headers
done
for lib in \$(find /usr/local/destination_branch/lib /usr/local/source_branch/lib -maxdepth 1 -name 'lib*.so' -printf '%f\n' | sort -u); do
  w=\${ABI_WORK}/\${lib}
  mkdir -p \${w}
  for pair in base:destination_branch pr:source_branch; do
    side=\${pair%%:*}
    prefix=/usr/local/\${pair#*:}
    if [[ -e \${prefix}/lib/\${lib} ]]; then
      if ! abidw --headers-dir \${prefix}/include \${prefix}/lib/\${lib} > \${w}/\${side}.abi 2> \${w}/\${side}.abidw.log; then
        echo "abidw failed on \${prefix}/lib/\${lib}" | tee -a \${w}/abidw.failed
        tail -n 50 \${w}/\${side}.abidw.log
      fi
    fi
  done
  if [[ -f \${w}/base.abi && -f \${w}/pr.abi && ! -f \${w}/abidw.failed ]]; then
    rc=0
    abidiff --leaf-changes-only --impacted-interfaces --no-unreferenced-symbols \\
      \${w}/base.abi \${w}/pr.abi > \${w}/abidiff.txt || rc=\$?
    echo \${rc} > \${w}/abidiff.rc
    # TEST ONLY: the same comparison on the .so files must print the same
    abidiff --leaf-changes-only --impacted-interfaces --no-unreferenced-symbols \\
      --hd1 /usr/local/destination_branch/include --hd2 /usr/local/source_branch/include \\
      /usr/local/destination_branch/lib/\${lib} /usr/local/source_branch/lib/\${lib} > \${w}/abidiff_so.txt || true
    echo "TEST ONLY .so vs ABIXML abidiff for \${lib}:"
    diff \${w}/abidiff.txt \${w}/abidiff_so.txt && echo 'identical' || true
  fi
done
# Writes reports/compat_report.html and reports/verdict, overwriting the
# previous run's. Source links need the build path in the debug info: today
# /tmp/<lib>; the workspace checkout once the compiler cache builds there
python3 $WORKSPACE/scripts/jenkins-scripts/tools/abidiff_report.py \\
  --work-dir \${ABI_WORK} --out-dir \${REPORTS_DIR} \\
  --lib-name ${ABI_JOB_SOFTWARE_NAME} \\
  --dest-branch ${DEST_BRANCH} --src-branch ${SRC_BRANCH} \\
  --base-repo ${ABI_JOB_BASE_REPO} --base-commit \${BASE_COMMIT} \\
  --src-repo ${SRC_REPO} --src-commit \${SOURCE_COMMIT} \\
  --source-prefix /tmp/${ABI_JOB_SOFTWARE_NAME} \\
  --source-prefix $WORKSPACE/${ABI_JOB_SOFTWARE_NAME}
echo '# END SECTION'

if [ `expr length "${ABI_JOB_POSTCHECKER_HOOK} "` -gt 1 ]; then
echo '# BEGIN SECTION: running post ABI hook'
${ABI_JOB_POSTABI_HOOK}
echo '# END SECTION'
fi
DELIM

OSRF_REPOS_TO_USE=${ABI_JOB_REPOS}
DEPENDENCY_PKGS="${ABI_JOB_PKG_DEPENDENCIES} \
                  git \
                  abigail-tools \
                  python3 \
                  ca-certificates"

. ${SCRIPT_DIR}/lib/docker_generate_dockerfile.bash
. ${SCRIPT_DIR}/lib/docker_run.bash

# reports/verdict comes from abidiff_report.py. Exit 3 marks the build
# UNSTABLE (unstableReturn of the job's shell step), anything else fails it.
case "$(cat ${WORKSPACE}/reports/verdict 2>/dev/null)" in
  compatible) ;;
  incompatible) echo 'ABI checker: incompatible changes, see the API_ABI report'; exit 3 ;;
  *) echo 'ABI checker: no verdict or checker error, see the API_ABI report'; exit 1 ;;
esac
