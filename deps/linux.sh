# Sourced by BuildLinux.sh for -d. CI hashes this recipe separately from application packaging.
if [[ -n "$BUILD_WIPE" ]]; then
    rm -rf deps/build
fi
mkdir -p deps/build

echo "[1/8] Configuring dependencies ..."
args=(-DDEP_WX_GTK3=OFF)
if [[ -n "$FOUND_GTK3_DEV" ]]; then
    args=(-DDEP_WX_GTK3=ON)
fi
if [[ -n "$BUILD_DEBUG" ]]; then
    # Keep the existing Release configuration pass. Only the main tree is built.
    mkdir -p deps/build/release
    pushd deps/build/release > /dev/null
    cmake ../.. -DDESTDIR="../destdir" "${args[@]}"
    popd > /dev/null
    args+=(-DCMAKE_BUILD_TYPE=Debug)
fi

pushd deps/build > /dev/null
cmake .. "${args[@]}"
echo "[2/8] Building dependencies ..."
make -j"$NCORES"
popd > /dev/null
