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

// TEST ONLY, never merge: compiler cache (sccache) of gazebo-tooling/release-tools#1607
// on a production agent. A gz-math branch CI job as gazebo_libs.dsl makes it,
// pinned to the non GPU amd64 agents, with no triggers, mails or retries: run
// it by hand. The first build fills the cache, the second one reads it.
def sccache_job = job('_test_sccache_gz_math-ci-noble-amd64')
OSRFLinuxCompilation.create(sccache_job)
OSRFGitHub.create(sccache_job, 'gazebosim/gz-math', '${sha1}', 'gz-math')
sccache_job.with {
  label Globals.nontest_label('docker && !gpu-nvidia')
  parameters {
    stringParam('sha1', 'gz-math8', 'Branch of gz-math to build')
  }
  configure { project ->
    (project / 'publishers').children().removeAll {
      it.name() in ['hudson.plugins.emailext.ExtendedEmailPublisher',
                    'com.chikli.hudson.plugin.naginator.NaginatorPublisher']
    }
    def params = project / 'properties' / 'hudson.model.ParametersDefinitionProperty' / 'parameterDefinitions'
    def rtools = params.children().find { (it / 'name').text() == 'RTOOLS_BRANCH' }
    (rtools / 'defaultValue').setValue('jrivero/sccache_prod_test')
  }
  steps {
    shell("""\
          #!/bin/bash -xe

          export SCCACHE_MODE=rw
          export BUILDING_SOFTWARE_DIRECTORY=gz-math
          export DISTRO=noble
          export ARCH=amd64
          /bin/bash -xe ./scripts/jenkins-scripts/docker/gz_math-compilation.bash
          """.stripIndent())
  }
}
