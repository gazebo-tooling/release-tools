package _configs_

import javaposse.jobdsl.dsl.Job

/*
  -> OSRFWinBase
  -> GenericCompilation
  -> OSRFCompilerWarnings (MsBuild)
*/
class OSRFWinCompilation extends OSRFWinBase
{
  static void create(Job job, enable_testing = true, enable_cmake_warnings = false)
  {
    OSRFWinBase.create(job)

    /* Properties from generic compilations */
    GenericCompilation.create(job, enable_testing)

    job.with
    {
      parameters {
	  stringParam('BUILD_TYPE', 'Release','Release|Debug compilation type for MSVC')
      }
    } // end of job

    OSRFCompilerWarnings.create(job, 'MsBuild', enable_cmake_warnings)
  } // end of method createJob
} // end of class
