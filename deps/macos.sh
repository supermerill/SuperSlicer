# Sourced by BuildMacOS.sh. CI hashes this recipe separately from application packaging.
export CMAKE_POLICY_VERSION_MINIMUM=3.5
export LIBRARY_PATH=$LIBRARY_PATH:$(brew --prefix zstd)/lib/
if [[ -z "$BUILD_DEPS" ]]; then
    return 0
fi

if [[ -n "$BUILD_WIPE" ]]; then
    rm -rf deps/build || exit 1
fi
mkdir -p deps/build || exit 1
pushd deps/build > /dev/null || exit 1

echo "[3/8] Configuring dependencies for $BUILD_ARCH ..."
args=(-DCMAKE_OSX_DEPLOYMENT_TARGET=10.14 "-DCMAKE_OSX_ARCHITECTURES:STRING=$BUILD_ARCH")
if [[ -n "$BUILD_DEBUG" ]]; then
    args+=(-DCMAKE_BUILD_TYPE=Debug)
fi
cmake .. "${args[@]}" || exit 1

# Keep the existing serial order between projects, with parallel builds inside each.
for project in OCCT CGAL GLEW OpenCSG Cereal NLopt TBB OpenEXR Qhull wxWidgets \
               EXPAT PNG JPEG NanoSVG Boost Blosc OpenVDB heatshrink LibBGCode GMP MPFR Catch2; do
    echo "[4/8] Building dep_$project ..."
    make "dep_$project" -j"$NCORES"
done
# The default target builds any remaining required projects and determines success.
make -j"$NCORES" || exit 1
popd > /dev/null
