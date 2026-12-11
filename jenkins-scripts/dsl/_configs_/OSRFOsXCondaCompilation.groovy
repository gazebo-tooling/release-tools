package _configs_

import javaposse.jobdsl.dsl.Job
import _configs_.Globals

/*
  -> OSRFUNIXBase
  -> GenericCompilation
  -> OSRFCompilerWarnings (Clang)

  Implements:
    - run on the macOS arm64 agents, without the brew parameters
    - BUILD_TYPE parameter, RelWithDebInfo as in the brew builds
*/
class OSRFOsXCondaCompilation extends OSRFUNIXBase
{
  static void create(Job job, boolean enable_testing, boolean enable_cmake_warnings)
  {
    OSRFUNIXBase.create(job)

    /* Properties from generic compilations */
    GenericCompilation.create(job, enable_testing)

    job.with
    {
      label Globals.nontest_label("osx && arm64")

      parameters {
        stringParam('BUILD_TYPE', 'RelWithDebInfo', 'RelWithDebInfo|Release|Debug CMake build type')
      }
    }

    OSRFCompilerWarnings.create(job, 'Clang', enable_cmake_warnings)
  } // end of method create
} // end of class
