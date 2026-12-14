#!/bin/bash
#
# This script can download and compile dependencies, compile SuperSlicer
# and optional build a .tgz and an appimage.
#
# Original script from SuperSlicer by supermerill https://github.com/supermerill/SuperSlicer
#
# Change log:
#
# 20 Nov 2023, wschadow, branding and minor changes
# 01 Jan 2024, wschadow, added build options
#

set -e # exit on first error

export ROOT=`pwd`
export NCORES=`nproc`

function usage() {
    echo "Usage: ./BuildLinux.sh [-h][-u][-w][-g][-b][-r][-d][-s][-l][-t][-i][-v]"
    echo "   -h: this message"
    echo "   -u: only update dependency packets (optional and need sudo)"
    echo "   -w: wipe build directories before building"
    echo "   -g: force gtk2 build"
    echo "   -b: build in debug mode"
    echo "   -r: clean dependencies"
    echo "   -d: build deps"
    echo "   -s: build Slic3r and prepare the staging tree"
    echo "   -l: update the language .pot file (requires -s)"
    echo "   -t: enable tests when configuring with -s"
    echo "   -i: publish .tgz and AppImage without modifying staging from this or an earlier -s"
    echo "   -v: change the version 'UNKNOWN' to today's date (with -s only)"
    echo -e "\n   For a first use, you want to 'sudo ./BuildLinux.sh -u'"
    echo -e "   and then './BuildLinux.sh -dsi'\n"
    exit 0
}

function check_operating_system() {
# check operating system

    OS_FOUND=$( command -v uname)

    case   $( "${OS_FOUND}" | tr '[:upper:]' '[:lower:]') in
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

    echo
    if [ $TARGET_OS == "linux" ]; then
        if [ $(uname -m) == "x86_64" ]; then
            echo -e "$(tput setaf 2)Linux 64-bit found$(tput sgr0)\n"
            Processor="64"
        elif [[ $(uname -m) == "i386" || $(uname -m) == "i686" ]]; then
            echo "$(tput setaf 2)Linux 32-bit found$(tput sgr0)\n"
            Processor="32"
        else
            echo "$(tput setaf 1)Unsupported OS: Linux $(uname -m)"
            exit -1
        fi
    else
        echo -e "$(tput setaf 1)This script doesn't support your Operating system!"
        echo -e "Please use Linux 64-bit or Windows 10 64-bit with Linux subsystem / git-bash.$(tput sgr0)\n"
        exit -1
    fi
}

function check_available_memory_and_disk() {
    FREE_MEM_GB=$(free -g -t | grep 'Mem:' | rev | cut -d" " -f1 | rev)
    MIN_MEM_GB=3

    FREE_DISK_KB=$(df -k . | tail -1 | awk '{print $4}')
    MIN_DISK_KB=$((10 * 1024 * 1024))

    if [ ${FREE_MEM_GB} -le ${MIN_MEM_GB} ]; then
        echo -e "\nERROR: SuperSlicer Builder requires at least ${MIN_MEM_GB}G of 'available' mem (systen has only ${FREE_MEM_GB}G available)"
        echo && free -h && echo
        exit 2
    fi

    if [[ ${FREE_DISK_KB} -le ${MIN_DISK_KB} ]]; then
        echo -e "\nERROR: SuperSlicer Builder requires at least $(echo ${MIN_DISK_KB} |awk '{ printf "%.1fG\n", $1/1024/1024; }') (systen has only $(echo ${FREE_DISK_KB} | awk '{ printf "%.1fG\n", $1/1024/1024; }') disk free)"
        echo && df -h . && echo
        exit 1
    fi
}

function check_distribution() {
    DISTRIBUTION=$(awk -F= '/^ID=/ {print $2}' /etc/os-release)
    # treat ubuntu as debian
    if [ "${DISTRIBUTION}" == "ubuntu" ] || [ "${DISTRIBUTION}" == "linuxmint" ]
    then
        DISTRIBUTION="debian"
    fi
    echo -e "$(tput setaf 2)${DISTRIBUTION} found$(tput sgr0)\n"
    if [ ! -f ./src/platform/unix/linux.d/${DISTRIBUTION} ]
    then
        echo "Your distribution does not appear to be currently supported by these build scripts"
        exit 1
    fi
}

#=======================================================================================

check_operating_system
check_distribution
check_available_memory_and_disk

#---------------------------------------------------------------------------------------
#check command line arguments
unset name
while getopts ":bdghilrstuvw" opt; do
    case ${opt} in
        u )
            UPDATE_LIB="1"
            ;;
        i )
            BUILD_IMAGE="1"
            ;;
        d )
            BUILD_DEPS="1"
            ;;
        s )
            BUILD_SLIC3R="1"
            ;;
        l )
            UPDATE_POTFILE="1"
            ;;
        t )
            BUILD_TESTS="1"
            ;;
        b )
            BUILD_DEBUG="1"
            ;;
        g )
            FORCE_GTK2="-g"
            ;;
        r )
            BUILD_CLEANDEPEND="1"
            ;;
        v )
            VERSION_DATE="1"
            ;;
        w )
            BUILD_WIPE="1"
            ;;
        h ) usage
#            exit 0
            ;;
        * ) usage
#            exit 0
            ;;
    esac
done


if [ ${OPTIND} -eq 1 ]
then
    usage
    exit 0
fi

#---------------------------------------------------------------------------------------

# check installation of required packages or update when -u is set

source ./src/platform/unix/linux.d/${DISTRIBUTION}

if [[ "$DISTRIBUTION" == debian ]]; then
    FOUND_GTK3_DEV=$(dpkg -l 'libgtk*' | grep gtk-3-dev || true)
fi
gtk=3
gtk3=ON
if [[ -n "$FORCE_GTK2" || -z "$FOUND_GTK3_DEV" ]]; then
    gtk=2
    gtk3=OFF
    FORCE_GTK2=-g
fi

if [[ -n "$BUILD_DEPS" ]]
then
    if [[ -n $BUILD_WIPE ]]
    then
       echo -e "\n wiping deps/build directory...\n"
       rm -fr deps/build
       echo -e " ... done\n"
    fi
    # mkdir build in deps
    if [ ! -d "deps/build" ]
    then
        mkdir deps/build
    fi
    echo -e "[1/8] Configuring dependencies ...\n"
    BUILD_ARGS="-DDEP_WX_GTK3:BOOL=$gtk3"
    if [[ -n "$BUILD_DEBUG" ]]
    then
        # have to build deps with debug & release or the cmake won't find evrything it needs
    if [ ! -d "deps/build/release" ]
    then
        mkdir deps/build/release
    fi
        pushd deps/build/release > /dev/null
        cmake ../.. -DDESTDIR="../destdir" $BUILD_ARGS
        popd > /dev/null
        BUILD_ARGS="${BUILD_ARGS} -DCMAKE_BUILD_TYPE=Debug"
    fi

    pushd deps/build > /dev/null
    cmake .. $BUILD_ARGS
    echo -e "\n ... done\n"

    echo -e "\n[2/8] Building dependencies...\n"
    # make deps
    make -j$NCORES
    popd > /dev/null
    echo -e "\n ... done\n"
fi

if [[ -n "$BUILD_DEPS$BUILD_SLIC3R$BUILD_IMAGE" ]]; then
    cache=deps/build/CMakeCache.txt
    record=deps/build/destdir/linux-gtk.txt
    if [[ -n "$BUILD_DEPS" || -f "$cache" ]]; then
        configured=$(sed -n 's/^DEP_WX_GTK3:BOOL=//p' "$cache") || {
            echo "Cannot read $cache; rerun -d" >&2; exit 1;
        }
        if [[ "$configured" != "$gtk3" ]]; then
            echo "Requested GTK$gtk (DEP_WX_GTK3=$gtk3), configured DEP_WX_GTK3=${configured:-missing}; rerun -d" >&2
            exit 1
        fi
    fi
    # CI restores destdir without the dependency build tree.
    if [[ -n "$BUILD_DEPS" ]]; then
        echo "GTK$gtk" > "$record" || { echo "Cannot write $record; rerun -d" >&2; exit 1; }
    elif [[ ! -f "$cache" || -f "$record" ]]; then
        configured=$(cat "$record") || { echo "Cannot read $record; rerun -d" >&2; exit 1; }
        if [[ "$configured" != "GTK$gtk" ]]; then
            echo "Requested GTK$gtk, cached dependencies use $configured; rerun -d" >&2
            exit 1
        fi
    fi
fi

if [[ -n "$BUILD_CLEANDEPEND" ]]
then
    echo -e "[3/8] Cleaning dependencies...\n"
    pushd deps/build > /dev/null
    rm -fr dep_*
    popd > /dev/null
    echo -e " ... done\n"
fi

config=Release
if [[ -n "$BUILD_DEBUG" ]]; then config=Debug; fi
export SLIC3R_IMAGE_CONFIG="$config"
if [[ -n "$BUILD_SLIC3R" ]]
then
    echo -e "[4/8] Configuring SuperSlicer ...\n"
    if [[ -n $BUILD_WIPE ]]
    then
       echo -n "wiping build directory ..."
       rm -fr build
       echo " done"
    fi

	echo -n "Updating submodules ..."
	{
		# update submodule profiles
		pushd resources/profiles
		git submodule update --init
		popd
	} #> $ROOT/build/Build.log # Capture all command output
	echo " done"

	if [[ -n $VERSION_DATE ]]
    then
		echo -n "Changing date in version ..."
		# change date in version
		sed "s/+UNKNOWN/-$(date '+%F')/" version.inc > version.date.inc
		echo " done"
	else
		sed "s/+UNKNOWN//" version.inc > version.date.inc
    fi
	
    # mkdir build
    if [ ! -d "build" ]
    then
    mkdir build
    fi

    tests=OFF
    if [[ -n "$BUILD_TESTS" ]]; then tests=ON; fi
    cmake -S . -B build -DCMAKE_PREFIX_PATH="$PWD/deps/build/destdir/usr/local" -DSLIC3R_STATIC=1 \
        -DCMAKE_BUILD_TYPE:STRING="$config" -DSLIC3R_BUILD_TESTS:BOOL="$tests" -DSLIC3R_GTK:STRING="$gtk"
    grep -Fx "SLIC3R_BUILD_TESTS:BOOL=$tests" build/CMakeCache.txt || {
        echo "Reconfigure with -s: expected SLIC3R_BUILD_TESTS=$tests" >&2; exit 1;
    }
fi

if [[ -n "$BUILD_SLIC3R$BUILD_IMAGE" ]]; then
    grep -Fx "CMAKE_HOME_DIRECTORY:INTERNAL=$PWD" build/CMakeCache.txt || {
        echo "Reconfigure with -s: expected source directory $PWD" >&2; exit 1;
    }
    configured=$(sed -n 's/^SLIC3R_GTK:STRING=//p' build/CMakeCache.txt)
    if [[ "$configured" != "$gtk" ]]; then
        echo "Requested GTK$gtk, configured GTK${configured:-unknown}; rerun -s" >&2
        exit 1
    fi
    generator=$(sed -n 's/^CMAKE_GENERATOR:INTERNAL=//p' build/CMakeCache.txt)
    case "$generator" in
        "Ninja Multi-Config") configs=$(sed -n 's/^CMAKE_CONFIGURATION_TYPES:STRING=//p' build/CMakeCache.txt) ;;
        "Unix Makefiles"|Ninja) configs=$(sed -n 's/^CMAKE_BUILD_TYPE:STRING=//p' build/CMakeCache.txt) ;;
        *) echo "Unsupported generator: $generator; rerun -s" >&2; exit 1 ;;
    esac
    if [[ ";$configs;" != *";$config;"* ]]; then
        echo "Reconfigure with -s: expected $config, configured $configs" >&2; exit 1
    fi
    version=version.inc
    if [[ -f version.date.inc ]]; then version=version.date.inc; fi
    entry="$version $(sha256sum "$version" | cut -d' ' -f1)"
    grep -Fx "$entry" build/src/generated-resources/version-input || {
        echo "Reconfigure with -s: expected $entry" >&2; exit 1;
    }
    cd build
    targets=(Slic3r OCCTWrapper plugin_packages)
    if [[ -n "$BUILD_SLIC3R" && -n "$UPDATE_POTFILE" ]]; then targets+=(gettext_make_pot); fi
    for target in "${targets[@]}" gettext_po_to_mo; do
        retry=-s
        if [[ "$target" == gettext_make_pot ]]; then retry="-s -l"; fi
        cmake --build . --config "$config" --parallel "$NCORES" --target "$target" || {
            echo "Failed to build $target; rerun BuildLinux.sh $retry with the original build and GTK options" >&2; exit 1;
        }
    done
    if [[ -n "$BUILD_SLIC3R" ]]; then bash src/BuildLinuxImage.sh -a $FORCE_GTK2; fi
    if [[ -n "$BUILD_IMAGE" ]]; then bash src/BuildLinuxImage.sh -i $FORCE_GTK2; fi
fi
