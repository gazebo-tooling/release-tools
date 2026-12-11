package _configs_

import javaposse.jobdsl.dsl.Job

/*
  -> OSRFLinuxBase

  Implements:
    - priority 200
    - logrotator
    - concurrent builds
    - parameter: DEST_BRANCH, SRC_BRANCH
    - set description
    - publish report in HTML
    - archive the HTML report
*/

class OSRFLinuxABIGitHub
{
  static void create(Job job)
  {
    OSRFLinuxBase.create(job)

    GenericMail.update_field(job, 'defaultSubject',
                    '$PROJECT_NAME - Branches: $DEST_BRANCH, $SRC_BRANCH (#$BUILD_NUMBER) - $BUILD_STATUS!')
    GenericMail.update_field(job, 'defaultContent',
                    '$JOB_DESCRIPTION \n' +
                    'destination branch: $DEST_BRANCH \n' +
                    'source branch:      $SRC_BRANCH \n' +
                    'source repository:  $SRC_REPO \n' +
                    'RTOOLS branch:      $RTOOLS_BRANCH \n' +
                    GenericMail.get_default_content() + '\n' +
                    'ABI report   : $BUILD_URL/API_ABI_report/\n')

    job.with
    {
      properties {
        priority 200
      }

      logRotator {
        artifactNumToKeep(10)
        numToKeep(125)
      }

      concurrentBuild(true)

      throttleConcurrentBuilds {
        maxPerNode(1)
        maxTotal(5)
      }

      parameters {
        stringParam("DEST_BRANCH", null,
                    'Branch to use as base for the comparison')
        stringParam("SRC_BRANCH", null,
                    'Git BRANCH (not pr refspec) to use to compare against DEST_BRANCH')
        stringParam('SRC_REPO', null,
                    'URL pointing to repository containing SRC_BRANCH')
        stringParam("JOB_DESCRIPTION", "",
                    'Description of the job for informational purposes.')
      }

      steps {
        systemGroovyCommand("""\
          job_description = build.buildVariableResolver.resolve("JOB_DESCRIPTION")

          if (job_description == "")
          {
            job_description = 'destination branch: ' +
              '<b>' + build.buildVariableResolver.resolve('DEST_BRANCH') + '</b><br />' +
              'source branch: ' +
              '<b>' + build.buildVariableResolver.resolve('SRC_BRANCH') + '</b><br />' +
              'source repository: ' +
              '<b>' + build.buildVariableResolver.resolve('SRC_REPO') + '</b><br />' +
              '<br />' +
              'RTOOLS_BRANCH: ' + build.buildVariableResolver.resolve('RTOOLS_BRANCH');
          }

          build.setDescription(job_description)
          """.stripIndent()
        )
      }

      publishers {
          publishHtml {
              report('reports/') {
                  reportFiles('compat_report.html')
                  reportName('API_ABI report')
                  keepAll()
                  allowMissing(false)
                  alwaysLinkToLastBuild()
              }
          }
      }

      // Archive the report too: the build page then links it as a full page,
      // where its GitHub links open (they can't inside the HTML Publisher frame)
      configure { project ->
        def artifacts = project / 'publishers' / 'hudson.tasks.ArtifactArchiver' / 'artifacts'
        artifacts.setValue(artifacts.text() + ',reports/compat_report.html')
      }
    } // end of with
  } // end of create
} // end of class
