#!/bin/bash
#
# This script can download and compile dependencies, compile SuperSlicer
# and optionally publish a .tgz and a DMG.
#
# Original script from SuperSlicer by supermerill https://github.com/supermerill/SuperSlicer
#
# Change log:
#
# 20 Nov 2023, wschadow, branding and minor changes
# 01 Jan 2024, wschadow, added build options
#

export ROOT=`pwd`
export NCORES=`sysctl -n hw.ncpu`
export CMAKE_POLICY_VERSION_MINIMUM=3.5

OS_FOUND=$( command -v uname)

case $( "${OS_FOUND}" | tr '[:upper:]' '[:lower:]') in
  linux*)
    TARGET_OS="linux"
   ;;
  msys*|cygwin*|mingw*)
    # or possible 'bash on windows'
    TARGET_OS='windows'
   ;;
  nt|win*)
    TARGET_OS='windows'
    ;;
  darwin)
    TARGET_OS='macos'
    ;;
  *)
    TARGET_OS='unknown'
    ;;
esac

export TERM=xterm-256color 

# check operating system
BUILD_IMG_ARCH=""
echo
if [ $TARGET_OS == "macos" ]; then
    if [ $(uname -m) == "x86_64" ]; then
        echo -e "$(tput setaf 2)macOS x86_64 found$(tput sgr0)\n"
        Processor="x86_64"
        BUILD_IMG_ARCH="-x"
        echo "x86 BUILD_IMG_ARCH=${BUILD_IMG_ARCH}\n"
    elif [[ $(uname -m) == "i386" || $(uname -m) == "i686" ]]; then
        echo "$(tput setaf 2)macOS i386 / i686 (arm?) found$(tput sgr0)\n"
        Processor="arm64"
        BUILD_IMG_ARCH="-a"
    elif [ $(uname -m) == "arm64" ]; then
        echo "$(tput setaf 2)macOS arm64 found$(tput sgr0)\n"
        Processor="arm64"
        BUILD_IMG_ARCH="-a"
    else
        echo "$(tput setaf 1)Unsupported OS: macOS $(uname -m)"
        exit -1
    fi
else
    echo -e "$(tput setaf 1)This script doesn't support your Operating system!"
    echo -e "Please use a macOS.$(tput sgr0)\n"
    exit -1
fi
echo "BUILD_IMG_ARCH=${BUILD_IMG_ARCH}\n"

# Check if CMake is installed
export CMAKE_INSTALLED=`which cmake`
if [[ -z "$CMAKE_INSTALLED" ]]
then
    echo "Can't find CMake. Either is not installed or not in the PATH. Aborting!"
    exit -1
fi

BUILD_ARCH="$Processor"

while getopts ":idaxbhcsltwrv" opt; do
  case ${opt} in
    i )
        BUILD_IMAGE="1"
        ;;
    d )
        BUILD_DEPS="1"
        ;;
    a )
        BUILD_ARCH="arm64"
        BUILD_IMG_ARCH="-a"
        ;;
    x )
        BUILD_ARCH="x86_64"
        BUILD_IMG_ARCH="-x"
        ;;
    b )
        BUILD_DEBUG="1"
        ;;
    s )
        BUILD_SLIC3R="1"
        ;;
    t)
        BUILD_TESTS="1"
        ;;
    l )
        UPDATE_POTFILE="1"
        ;;
    c)
        BUILD_XCODE="1"
        ;;
    v) VERSION_DATE=1 ;;
    w )
        BUILD_WIPE="1"
        ;;
    r )
        BUILD_CLEANDEPEND="1"
        ;;
    h ) show_help=yes
        ;;
    * ) exit 2 ;;
  esac
done

if [[ $OPTIND -eq 1 || -n "$show_help" ]]
then
    echo "Usage: ./BuildMacOS.sh [-h][-w][-d][-r][-a][-x][-b][-c][-s][-l][-t][-i][-v]"
    echo "   -h: this message"
    echo "   -w: wipe build directories before building"
    echo "   -d: build dependencies"
    echo "   -r: clean dependencies building files (reduce disk usage)"
    echo "   -a: build for arm64 (Apple Silicon)"
    echo "   -x: build for x86_64 (Intel)"
    echo "   -b: build with debug symbols"
    echo "   -c: build for XCode"
    echo "   -s: build Slic3r and prepare the staging bundle"
    echo "   -l: update the language .pot file (requires -s)"
    echo "   -t: enable tests when configuring a native build with -s"
    echo "   -v: replace UNKNOWN with today's date when configuring with -s"
    echo "   -i: publish .tgz and DMG without modifying staging from this or an earlier -s"
    exit 0
fi

echo "Build architecture: ${BUILD_ARCH}"
echo "Build IMG_ARCH=${BUILD_IMG_ARCH}\n"

export BUILD_ARCH
set -e
zstd_prefix=$(brew --prefix zstd)
export LIBRARY_PATH=$LIBRARY_PATH:$zstd_prefix/lib/

echo -n "[1/8] Updating submodules..."
{
    # update submodule profiles
    pushd resources/profiles || { echo "Cannot enter resources/profiles; rerun -s" >&2; exit 1; }
    git submodule update --init || { echo "Profile update failed; rerun -s" >&2; exit 1; }
    popd || { echo "Cannot leave resources/profiles; rerun -s" >&2; exit 1; }
} #> $ROOT/build/Build.log # Capture all command output
echo "done"


config=Release
if [[ -n "$BUILD_DEBUG" ]]; then config=Debug; fi
export SLIC3R_IMAGE_CONFIG="$config"
deployment=15.0
selection="$deployment $BUILD_ARCH $config"

if [[ -n "$BUILD_DEPS" ]]
then
    if [[ -n $BUILD_WIPE ]]
    then
       echo -e "\n wiping deps/build directory ...\n"
       rm -fr deps/build
       echo -e " ... done\n"
    fi
    # mkdir in deps
    if [ ! -d "deps/build" ]
    then
        mkdir deps/build
    fi
    echo -e " \n[3/8] Configuring dependencies ... \n"
    pushd deps/build > /dev/null || { echo "Cannot enter deps/build; rerun -d" >&2; exit 1; }
    cmake .. -DCMAKE_OSX_ARCHITECTURES:STRING="$BUILD_ARCH" -DCMAKE_BUILD_TYPE:STRING="$config" \
        -DCMAKE_OSX_DEPLOYMENT_TARGET:STRING="$deployment" || {
        echo "Dependency configuration failed; rerun -d" >&2
        exit 1
    }
    
    echo -e "[4/8] Building dependencies ...\n"
    # Use the configured dependency graph. macOS supplies CURL and does not need the Linux OpenSSL build.
    cmake --build . --config "$config" --parallel "$NCORES" --target deps || {
        echo "Dependency build failed for $selection; rerun -d" >&2; exit 1;
    }
    for entry in "CMAKE_OSX_ARCHITECTURES:STRING=$BUILD_ARCH" "CMAKE_OSX_DEPLOYMENT_TARGET:STRING=$deployment" \
        "CMAKE_BUILD_TYPE:STRING=$config"; do
        grep -Fx "$entry" CMakeCache.txt || { echo "Expected $entry in dependency cache; rerun -d" >&2; exit 1; }
    done
    echo "$selection" > destdir/macos-build.txt || { echo "Cannot record dependency selection; rerun -d" >&2; exit 1; }
    popd > /dev/null || { echo "Cannot leave deps/build; rerun -d" >&2; exit 1; }
fi

if [[ -n "$BUILD_CLEANDEPEND" ]]
then
    echo -e "[5/8] Cleaning dependencies...\n"
    pushd deps/build
    pwd
    rm -fr dep_*
    popd > /dev/null
    echo -e "\n ... done\n"
fi


if [[ -z "$BUILD_SLIC3R$BUILD_IMAGE" ]]; then exit 0; fi
grep -Fx "$selection" deps/build/destdir/macos-build.txt || {
    echo "Missing or incompatible macOS dependencies: rerun -d for $selection" >&2
    exit 1
}
generator="Unix Makefiles"
if [[ -n "$BUILD_XCODE" ]]; then generator=Xcode; fi
if [[ -n "$BUILD_SLIC3R" ]]
then
    echo -e "[4/8] Configuring Slicer ...\n"
    suffix=""
    if [[ -n "$VERSION_DATE" ]]; then suffix="-$(date '+%F')"; fi
    sed "s/+UNKNOWN/$suffix/" version.inc > version.date.inc || { echo "Cannot generate version.date.inc; rerun -s" >&2; exit 1; }

    if [[ -n $BUILD_WIPE ]]
    then
       echo -e "\n wiping build directory...\n"
       rm -fr build
       echo -e " ... done\n"
    fi

    # mkdir build
    if [ ! -d "build" ]
    then
        mkdir build
    fi

    tests=OFF
    if [[ -n "$BUILD_TESTS" ]]; then tests=ON; fi
    cmake -S . -B build -G "$generator" -DCMAKE_PREFIX_PATH="$PWD/deps/build/destdir/usr/local" \
        -DCMAKE_OSX_ARCHITECTURES:STRING="$BUILD_ARCH" -DCMAKE_BUILD_TYPE:STRING="$config" \
        -DCMAKE_OSX_DEPLOYMENT_TARGET:STRING="$deployment" -DSLIC3R_STATIC=1 \
        -DSLIC3R_MACOS_DISTRIBUTION:BOOL=ON -DSLIC3R_BUILD_TESTS:BOOL="$tests" || {
        echo "Application configuration failed; rerun -s" >&2; exit 1;
    }
    grep -Fx "SLIC3R_BUILD_TESTS:BOOL=$tests" build/CMakeCache.txt || {
        echo "Expected SLIC3R_BUILD_TESTS=$tests; rerun -s" >&2; exit 1;
    }
fi

for entry in "CMAKE_HOME_DIRECTORY:INTERNAL=$PWD" "CMAKE_GENERATOR:INTERNAL=$generator" \
    "CMAKE_OSX_ARCHITECTURES:STRING=$BUILD_ARCH" "CMAKE_OSX_DEPLOYMENT_TARGET:STRING=$deployment" \
    "CMAKE_BUILD_TYPE:STRING=$config" "SLIC3R_MACOS_DISTRIBUTION:BOOL=ON"; do
    grep -Fx "$entry" build/CMakeCache.txt || { echo "Reconfigure with -s: expected $entry" >&2; exit 1; }
done
version=version.inc
if [[ -f version.date.inc ]]; then version=version.date.inc; fi
grep -Fx "$version $(shasum -a 256 "$version" | cut -d' ' -f1)" build/src/generated-resources/version-input || {
    echo "Build version does not match $version; rerun -s" >&2; exit 1;
}
cd build || { echo "Cannot enter build directory; rerun -s" >&2; exit 1; }
targets=(Slic3r plugin_packages)
if [[ -n "$BUILD_SLIC3R" && -n "$UPDATE_POTFILE" ]]; then targets+=(gettext_make_pot); fi
for target in "${targets[@]}" gettext_po_to_mo; do
    retry=-s
    if [[ "$target" == gettext_make_pot ]]; then retry="-s -l"; fi
    cmake --build . --config "$config" --parallel "$NCORES" --target "$target" || {
        echo "Failed to build $target; rerun BuildMacOS.sh $retry with the original configuration, generator and architecture options" >&2; exit 1;
    }
done
if [[ -n "$BUILD_SLIC3R" ]]; then
    bash src/BuildMacOSImage.sh --prepare "$BUILD_IMG_ARCH" -z || { echo "Bundle preparation failed; rerun -s" >&2; exit 1; }
fi
if [[ -n "$BUILD_IMAGE" ]]; then
    bash src/BuildMacOSImage.sh -i "$BUILD_IMG_ARCH" -z || { echo "Publication failed; rerun -s -i" >&2; exit 1; }
fi
