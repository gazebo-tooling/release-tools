import _configs_.*
import javaposse.jobdsl.dsl.Job

Globals.default_emails = "jrivero@osrfoundation.org"

// Usual CI jobs
def ignition_ci_job = job("_test_job_from_dsl")
OSRFLinuxBase.create(ignition_ci_job)
def ignition_ci_job_mac_amd64 = job("_test_job_from_dsl_mac_amd64")
OSRFOsXBase.create(ignition_ci_job_mac_amd64, 'x86_64')
def ignition_ci_job_mac_arm64 = job("_test_job_from_dsl_mac_arm64")
OSRFOsXBase.create(ignition_ci_job_mac_arm64, 'arm64')
def ignition_ci_job_win = job("_test_job_from_dsl_win")
OSRFWinBase.create(ignition_ci_job_win)
def ignition_ci_pr_job = job("_test_pr_job_from_dsl")
OSRFLinuxCompilationAnyGitHub.create(ignition_ci_pr_job,
                                     'gazebosim/testing',
                                     false,
                                     false,
                                     ['main'])

// releasing testing job
def releasepy_job = job("_test_releasepy")
OSRFReleasepy.create(releasepy_job, [DRY_RUN: true, ONLY_BUMP_REVISION_LINUX: false])
releasepy_job.with {
      blockOn("_test_repository_uploader") {
        blockLevel('GLOBAL')
        scanQueueFor('ALL')
      }
}
// gz source testing job
def gz_source_job = job("_test_gz_source")
OSRFSourceCreation.create(gz_source_job, [
  PACKAGE: "gz-plugin2",
  PACKAGE_ALIAS: "gz-plugin2",
  SOURCE_REPO_URI: "https://github.com/gazebosim/gz-plugin.git",
  SOURCE_REPO_REF: "gz-plugin2"])
OSRFSourceCreation.call_uploader_and_releasepy(gz_source_job,
  'gz-plugin',
  '_test_repository_uploader',
  '_test_releasepy')
// repository_uploader fake test job

def pkg_sources_dir = 'pkgs'
def repo_uploader = job("_test_repository_uploader")
OSRFBase.create(repo_uploader)
repo_uploader.with
{
  label Globals.nontest_label("docker")

  wrappers {
      preBuildCleanup()
  }

  parameters
  {
    stringParam('PACKAGE_ALIAS','','Used by real repository_uploader')
    stringParam('S3_UPLOAD_PATH','', 'S3 path to upload')
    stringParam('S3_FILES_TO_UPLOAD','', 'S3 file names to upload')
    stringParam('UPLOAD_TO_REPO','none','repo to upload')
    stringParam("PROJECT_NAME_TO_COPY_ARTIFACTS",
                "",
                "Internal use: parent job name passed by the job to be used in copy artifacts")
  }

  steps
  {
    copyArtifacts('${PROJECT_NAME_TO_COPY_ARTIFACTS}')
   {
      includePatterns("${pkg_sources_dir}/*")
      buildSelector {
        upstreamBuild()
      }
    }

    shell("""\
          #!/bin/bash -xe

          # check that the tarball name actually exist

          ls -R \${WORKSPACE}

          for pkg in \$(ls ${pkg_sources_dir}/); do
            test -f \${WORKSPACE}/${pkg_sources_dir}/\${pkg}
          done

          echo "Fake upload of \${S3_FILES_TO_UPLOAD} to \${S3_UPLOAD_PATH}"
          # code copied from repository_uploader
          pkgs_path="\$WORKSPACE/pkgs"

          for pkg in \${S3_FILES_TO_UPLOAD}; do
            # S3_UPLOAD_PATH should be send by the upstream job
            if [[ -z \${S3_UPLOAD_PATH} ]]; then
              echo "S3_UPLOAD_PATH was not defined. Not uploading"
              exit 1
            fi

            # Seems important to upload the path with a final slash
            echo "WILL RUN: s3cmd put \${pkgs_path}/\${pkg} s3://osrf-distributions/\${S3_UPLOAD_PATH}"
          done


          """.stripIndent())
  }
}

// -------------------------------------------------------------------
def outdated_job_runner = job("_test_outdated_job_runner")
OSRFBase.create(outdated_job_runner)
outdated_job_runner.with
{
  label Globals.nontest_label("built-in")

  steps
  {
    systemGroovyCommand(readFileFromWorkspace('scripts/jenkins-scripts/tools/outdated-job-runner.groovy'))
  }
}

// --------------------------------------------------------------------
def test_credentials_token_job = job("_test_job_osrfbuild-credentials-token_from_dsl")
OSRFBase.create(test_credentials_token_job)
OSRFCredentials.setOSRFCrendentials(test_credentials_token_job,
                                    ['OSRFBUILD_GITHUB_TOKEN', 'OSRFBUILD_JENKINS_TOKEN'])
test_credentials_token_job.with
{
  label "docker"

  parameters
  {
    stringParam('TEST_JOB_TO_BUILD',
                '_test_dummy_callable',
                'Name of the job to build for checking server crendentials')
  }

  steps {
    shell("""\
          #!/bin/bash -xe

          URL_TO_BUILD="\${JENKINS_URL}/job/\${TEST_JOB_TO_BUILD}/build"

          echo " + Testing OSRFBUILD_JENKINS_TOKEN ability for calling jobs:"
          echo "   - \${URL_TO_BUILD}"

          # Warning: using verbose -v will reveal the token
          # If the node permissions are blocking the trigger, be sure of enabling AGENT:BUILD permissions
          # for OSRFBUILD_JENKINS_USER at Global security.
          curl -X POST --silent --fail --write '\\nReturn code: %{http_code}\\n' --user "\${OSRFBUILD_JENKINS_USER}:\${OSRFBUILD_JENKINS_TOKEN}" \${URL_TO_BUILD} --output /dev/null
          """.stripIndent())

    shell("""\
          #!/bin/bash -xe

          # Checking push permissions
          # See https://github.com/osrf/chef-osrf/issues/282 for restrictions on using new fine-grained tokens
          echo " + Testing OSRFBUILD_GITHUB_TOKEN ability to push into the fork osrfbuild/homebrew-simulation"
          echo "   (out of the test is the ability to create pull requests into osrf/homebrew-simulation)"
          rm -fr homebrew-simulation
          git clone https://github.com/\${OSRFBUILD_GITHUB_USER}/homebrew-simulation.git
          cd homebrew-simulation
          git config user.name \${OSRFBUILD_GITHUB_USER} --replace-all
          git config user.email "\${OSRFBUILD_GITHUB_USER}@openrobotics.org" --replace-all
          set +x
          git config url."https://osrfbuild:\${OSRFBUILD_GITHUB_TOKEN}@github.com/osrfbuild/homebrew-simulation.git".InsteadOf https://github.com/osrfbuild/homebrew-simulation.git
          set -x
          GIT_TERMINAL_PROMPT=0 git push -u origin master --dry-run
          """.stripIndent())
    }

    configure { project ->
      project / 'publishers' / 'org.jenkinsci.plugins.postbuildscript.PostBuildScript' << {
      config {
        scriptFiles()
        groovyScripts()
        buildSteps {
        'org.jenkinsci.plugins.postbuildscript.model.PostBuildStep' {
          results {
            string('SUCCESS')
            string('NOT_BUILT')
            string('ABORTED')
            string('FAILURE')
            string('UNSTABLE')
          }
          role('BOTH')
          executeOn('BOTH')
          buildSteps {
            'hudson.tasks.Shell' {
            command("""\
            #!/bin/bash -xe

            # remove config after the build ends unconditionally to avoid token leaks
            rm -fr \${WORKSPACE}/homebrew-simulation/.git/config
            """.stripIndent())
            configuredLocalRules()
            }
          } // buildSteps
          stopOnFailure('false')
        } // org.jenkinsci.plugins.postbuildscript.model.PostBuildStep
        } // buildSteps
        markBuildUnstable('false')
      } // config
      } // PostBuildScript
    } // configure

    wrappers {
      preBuildCleanup()
    }
}

def test_dummy_job = job("_test_dummy_callable")
OSRFCredentials.allowOsrfbuildToRunTheBuild(test_dummy_job)
test_dummy_job.with {
  label Globals.nontest_label("docker")

  logRotator {
    numToKeep(25)
  }
}

// TEST ONLY, never merge: compiler cache (sccache) on citest. Jobs as
// gazebo_libs.dsl makes them for noble, with no triggers: run them by hand.
// The branch build fills the cache, the other two read it.

// No mails and no automatic retries, and this branch of release-tools by default
def sccache_test_quiet = { sccache_job ->
  sccache_job.with {
    configure { project ->
      (project / 'publishers').children().removeAll {
        it.name() in ['hudson.plugins.emailext.ExtendedEmailPublisher',
                      'com.chikli.hudson.plugin.naginator.NaginatorPublisher']
      }
      def params = project / 'properties' / 'hudson.model.ParametersDefinitionProperty' / 'parameterDefinitions'
      def rtools = params.children().find { (it / 'name').text() == 'RTOOLS_BRANCH' }
      (rtools / 'defaultValue').setValue('jrivero/sccache_container_workspace_citest')
    }
  }
}

def sccache_test_shell = { lines ->
  (['#!/bin/bash -xe', ''] + lines).join('\n') + '\n'
}

// Per library:
//   branch  built by the branch job; DEST_BRANCH of the ABI job
//   pr      built by the PR job; SRC_BRANCH of the ABI job. A branch of the
//           gazebosim repository: the jobs do not fetch pull request refs.
//   extra   the pre_setup_script_hook of noble in gz-collections.yaml
//   no_gpu  the citest agent has no GPU: drop GPU_SUPPORT_NEEDED and run no
//           tests. The tests still compile.
[
  [lib: 'gz-math', branch: 'gz-math8', pr: 'gz-math8'],
  // gazebosim/sdformat#1803: the pull request job reused the sdformattest
  // module of the branch job, with the branch job's source path
  [lib: 'sdformat', branch: 'main', pr: 'main'],
  // gazebosim/gz-physics#1175
  [lib: 'gz-physics', branch: 'gz-physics7', pr: 'mergify/bp/gz-physics7/pr-1172',
   extra: ['export MAKE_JOBS=1']],
  // gazebosim/gz-sim#4265
  [lib: 'gz-sim', branch: 'gz-sim10', pr: 'mergify/bp/gz-sim10/pr-4252',
   no_gpu: true],
].each { t ->
  def prefix = t.lib.replaceAll('-', '_')
  def extra = t.extra ?: []
  def script = "./scripts/jenkins-scripts/docker/${prefix}-compilation.bash"
  def build = ["/bin/bash -xe ${script}"]
  if (t.no_gpu) {
    def nogpu_script = "./scripts/jenkins-scripts/docker/${prefix}_nogpu-compilation.bash"
    build = ["sed '/^export GPU_SUPPORT_NEEDED=true\$/d' ${script} > ${nogpu_script}",
             'export GENERIC_ENABLE_TESTS=false',
             "/bin/bash -xe ${nogpu_script}"]
  }

  [
    [name: "_test_sccache_${prefix}-ci-noble-amd64", mode: 'rw', branch: t.branch],
    [name: "_test_sccache_${prefix}-ci-pr_any-noble-amd64", mode: 'ro', branch: t.pr]
  ].each { j ->
    def sccache_job = job(j.name)
    OSRFLinuxCompilation.create(sccache_job, ! t.no_gpu)
    OSRFGitHub.create(sccache_job, "gazebosim/${t.lib}", '${sha1}', t.lib)
    sccache_test_quiet(sccache_job)
    sccache_job.with {
      parameters {
        stringParam('sha1', j.branch, "Branch of ${t.lib} to build")
        stringParam('EXTRA_CMAKE_PARAMS', '',
                    'Extra CMake arguments, for example warning flags')
      }
      steps {
        shell(sccache_test_shell(extra + [
          "export SCCACHE_MODE=${j.mode}",
          "export BUILDING_SOFTWARE_DIRECTORY=${t.lib}",
          'export BUILDING_EXTRA_CMAKE_PARAMS="${EXTRA_CMAKE_PARAMS}"',
          'export DISTRO=noble',
          'export ARCH=amd64'] + build))
      }
    }
  }

  def sccache_abi_job = job("_test_sccache_${prefix}-abichecker-noble-amd64")
  OSRFLinuxABIGitHub.create(sccache_abi_job)
  OSRFGitHub.create(sccache_abi_job, "gazebosim/${t.lib}", t.branch, t.lib)
  sccache_test_quiet(sccache_abi_job)
  sccache_abi_job.with {
    steps {
      shell(sccache_test_shell(extra + [
        'export SCCACHE_MODE=abi',
        'export DISTRO=noble',
        'export ARCH=amd64',
        "export DEST_BRANCH=\${DEST_BRANCH:-${t.branch}}",
        "export SRC_BRANCH=\${SRC_BRANCH:-${t.pr}}",
        "export SRC_REPO=\${SRC_REPO:-https://github.com/gazebosim/${t.lib}.git}",
        "export ABI_JOB_SOFTWARE_NAME=${t.lib}",
        '/bin/bash -xe ./scripts/jenkins-scripts/docker/gz-abichecker.bash']))
    }
    // Keep the checker's own logs (header compile errors, per side) next to
    // Dockerfile and build.sh
    configure { project ->
      def artifacts = project / publishers / 'hudson.tasks.ArtifactArchiver' / artifacts
      artifacts.setValue(artifacts.text() + ',abi_checker/logs/**')
    }
  }
}
