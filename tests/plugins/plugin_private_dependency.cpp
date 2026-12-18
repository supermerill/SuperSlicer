// The Windows loader test links a plugin to this DLL without copying this DLL
// next to the test executable. The import must resolve before registration runs.
//   register_plugin() calls private_plugin_value() to require the import and ignores the result.

// Return a constant without retaining data or throwing across the DLL boundary.
extern "C" __declspec(dllexport) int private_plugin_value() noexcept;

extern "C" __declspec(dllexport) int private_plugin_value() noexcept
{
    return 42;
}
