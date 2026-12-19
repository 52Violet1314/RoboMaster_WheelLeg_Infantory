# Run the simulation-only image from volatile memory. Never program XPI.
$ErrorActionPreference = 'Stop'
Push-Location $PSScriptRoot
try {
    & ./build.ps1 -Hil -Config Release -BuildType ram
    $elf = 'build_hil_ram/output/rm_hpm6750_mainctrl.elf'
    & ./tools/openocd/openocd.exe -s hpm_sdk_localized_for_hpm6750/boards/openocd -s tools/openocd `
        -f tools/openocd/wildfire_hpm6750.cfg `
        -c "adapter speed 1000; init; reset halt; wait_halt 2000; load_image $elf; verify_image $elf; resume 0; echo HIL_STARTED; shutdown"
    if ($LASTEXITCODE) { throw 'HIL RAM load failed' }
} finally { Pop-Location }
