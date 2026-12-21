#!/bin/bash
# Generates the abidiff_report.py test fixtures. From this directory:
#   docker run --rm -v "$PWD":/w ubuntu:24.04 \
#     bash -c "bash /w/generate.bash /w; chown -R $(id -u):$(id -g) /w"
# Layout per scenario (same contract as the job's work dir):
#   <out>/<scenario>/{base,pr}.headers
#   <out>/<scenario>/libmylib.so/{base.abi,pr.abi,abidiff.txt,abidiff.rc}
# Flags only append to existing lines or add lines at the end of a file, so
# the locations the tests check stay put.
set -e
OUT=${1:?output dir}
export DEBIAN_FRONTEND=noninteractive
apt-get update -qq >/dev/null && apt-get install -y -qq g++ abigail-tools >/dev/null 2>&1

# write_tree <dir> <flags...>: flags pick the variant of each part
write_tree() {
  local d=$1; shift
  local f=" $* "
  [ -e $d ] && mv $d "$(mktemp -d)/"
  [ -e /tmp/build ] && mv /tmp/build "$(mktemp -d)/"
  mkdir -p $d/include/mylib/components $d/src /tmp/build/include/mylib
  local add_t='int a, int b' model_extra='' config_extra='' virt='virtual double Area() const { return 1; }
    virtual double Perimeter() const { return 2; }' step_t=int counter='API extern int counter;' extra=''
  [[ $f == *" add_long "* ]] && add_t='long a, long b'
  [[ $f == *" model "* ]] && model_extra='int extra;'
  [[ $f == *" config "* ]] && config_extra='int b;'
  [[ $f == *" vtable "* ]] && virt='virtual double Perimeter() const { return 2; }
    virtual double Area() const { return 1; }'
  [[ $f == *" private "* ]] && step_t=long
  [[ $f == *" no_counter "* ]] && counter=''
  [[ $f == *" counter_long "* ]] && counter='API extern long counter;'
  [[ $f == *" additions "* ]] && extra='API int NewFunc(int x);
  API extern int added_var;'
  local runner_extra='' shape_extra='' tail=''
  [[ $f == *" shape_ctor "* ]] && shape_extra=' Shape(int x);'
  [[ $f == *" runner_member "* ]] && runner_extra+=' int state;'
  [[ $f == *" ctor_int "* ]] && runner_extra+=' Runner(int x);'
  [[ $f == *" ctor_long "* ]] && runner_extra+=' Runner(long x);'
  [[ $f == *" color"* ]] && tail='#include "mylib/color.hh"
namespace mylib { int ColorValue(Color c) { return (int)c; } }'
  if [[ $f == *" color"* ]]; then
    local blue=''
    [[ $f == *" color_blue "* ]] && blue=', Blue'
    cat > $d/include/mylib/color.hh <<EOF
#pragma once
#include "mylib/mylib.hh"
namespace mylib {
  enum Color { Red, Green$blue };
  API int ColorValue(Color c);
}
EOF
  fi
  cat > $d/include/mylib/mylib.hh <<EOF
#pragma once
#define API __attribute__((visibility("default")))
namespace mylib {
  API int Add($add_t);
  $counter
  $extra
  class API Shape {
   public:
    virtual ~Shape();$shape_extra
    $virt
  };
}
EOF
  cat > $d/include/mylib/Model.hh <<EOF
#pragma once
#include "mylib/mylib.hh"
namespace mylib {
  struct Model { int id; $model_extra };
  API int ModelId(const Model &m);
}
EOF
  cat > $d/include/mylib/components/Model.hh <<EOF
#pragma once
#include "mylib/mylib.hh"
namespace mylib { namespace components {
  struct Model { double v; };
  API double ModelValue(const Model &m);
} }
EOF
  cat > /tmp/build/include/mylib/config.hh <<EOF
#pragma once
#include "mylib/mylib.hh"
namespace mylib {
  struct Config { int a; $config_extra };
  API int ConfigA(const Config &c);
}
EOF
  cat > $d/src/private.hh <<EOF
#pragma once
#include "mylib/mylib.hh"
namespace mylib { class API Runner { public: int Step($step_t x);$runner_extra }; }
EOF
  local defs=''
  [[ $counter == *int* ]] && defs+='int counter = 1;'
  [[ $counter == *long* ]] && defs+='long counter = 1;'
  [[ $f == *" ctor_int "* ]] && defs+=' Runner::Runner(int x) { (void)x; }'
  [[ $f == *" ctor_long "* ]] && defs+=' Runner::Runner(long x) { (void)x; }'
  [[ $f == *" shape_ctor "* ]] && defs+=' Shape::Shape(int x) { (void)x; }'
  [[ -n $extra ]] && defs+=' int NewFunc(int x) { return x; } int added_var = 2;'
  cat > $d/src/lib.cc <<EOF
#include "mylib/mylib.hh"
#include "mylib/Model.hh"
#include "mylib/components/Model.hh"
#include "mylib/config.hh"
#include "private.hh"
namespace mylib {
  int Add($add_t) { return a + b; }
  $defs
  Shape::~Shape() {}
  int ModelId(const Model &m) { return m.id; }
  namespace components { double ModelValue(const Model &m) { return m.v; } }
  int ConfigA(const Config &c) { return c.a; }
  int Runner::Step($step_t x) { return (int)x; }
}
$tail
EOF
}

# side <scenario> <base|pr> <flags...>: build from /tmp/mylib like the job, install, dump
side() {
  local s=$1 side=$2; shift 2
  write_tree /tmp/mylib "$@"
  local inst=/tmp/install/$side
  [ -e $inst ] && mv $inst "$(mktemp -d)/"
  mkdir -p $inst/include/mylib1/mylib $inst/lib
  local g=-g
  [[ " $* " == *" nodebug "* ]] && g=''
  g++ -std=c++17 -O2 $g -fPIC -shared -fvisibility=hidden \
      -I/tmp/mylib/include -I/tmp/build/include -I/tmp/mylib/src \
      /tmp/mylib/src/lib.cc -o $inst/lib/libmylib.so
  cp -r /tmp/mylib/include/mylib/. /tmp/build/include/mylib/. $inst/include/mylib1/mylib/
  mkdir -p $OUT/$s/libmylib.so
  (cd $inst/include && find . -type f | sed 's:^\./::' | sort) > $OUT/$s/$side.headers
  abidw --headers-dir $inst/include $inst/lib/libmylib.so > $OUT/$s/libmylib.so/$side.abi
}

# scenario <name> <base flags> <pr flags> [extra abidiff options]
scenario() {
  local s=$1 base_flags=$2 pr_flags=$3 extra=$4
  side $s base $base_flags
  side $s pr $pr_flags
  local w=$OUT/$s/libmylib.so rc=0
  abidiff --leaf-changes-only --impacted-interfaces --no-unreferenced-symbols $extra \
    $w/base.abi $w/pr.abi > $w/abidiff.txt || rc=$?
  echo $rc > $w/abidiff.rc
  echo "== $s rc=$rc"; cat $w/abidiff.txt
}

abidiff --version
scenario same         ""  ""
scenario additions    ""  "additions"
scenario private_only ""  "private"
scenario var_changed  ""  "counter_long"
scenario breaks       ""  "add_long model config vtable private no_counter"
# Real abidiff output for what the parser and the privacy rule got wrong once
scenario enum_append    "color"          "color_blue"
scenario private_member ""               "runner_member"
scenario private_ctor   "ctor_int"       "ctor_long"
scenario public_ctor_removed "shape_ctor" ""
printf '[suppress_function]\n  name_regexp = .*NewFunc.*\n' > /tmp/supp.txt
scenario added_filtered ""               "additions" "--suppressions /tmp/supp.txt"
scenario no_debug_info  "nodebug additions" "nodebug"
