param(
    [string]$ClangDir = 'E:\APP\Matlab25\toolbox\sldrt\clang\win64',
    [string]$PythonExe = 'C:\Users\Administrator\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe',
    [switch]$Trim
)
$ErrorActionPreference='Stop'
Push-Location (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
try {
    $objects=@()
    $sources=@('Core/Src/route.c','Core/Src/route_uart.c','Core/Src/route_keys.c','tests/route/harness.c')
    $defines=@('-DARM_VISION_TEST_MODE=0')
    $buildDir='tests/route'
    if($Trim) {
        $buildDir='tmp/trim_route_host'
        $sources+='Core/Src/chassis_trim.c'
        $defines+='-DCHASSIS_VISUAL_TRIM_TEST_MODE=1'
        New-Item -ItemType Directory -Path $buildDir -Force | Out-Null
    }
    foreach($source in $sources) {
        $obj=Join-Path $buildDir ([IO.Path]::GetFileNameWithoutExtension($source)+'.obj')
        & (Join-Path $ClangDir 'clang.exe') -c -std=c99 @defines -Wall -Wextra -Werror -ffreestanding -fno-stack-protector -include tests/route/mock.h -ICore/Inc -Iimu $source -o $obj
        if($LASTEXITCODE -ne 0) { throw "Route host compilation failed: $source" }
        $objects+=$obj
    }
    $testDll=Join-Path $buildDir 'route_test.dll'
    & (Join-Path $ClangDir 'lld.exe') -flavor link /dll /noentry /nodefaultlib "/out:$testDll" $objects
    if($LASTEXITCODE -ne 0) { throw 'Route host link failed' }
    if($Trim) { & $PythonExe -B tests/route/run_trim_tests.py $testDll }
    else { & $PythonExe -B tests/route/run_tests.py }
    if($LASTEXITCODE -ne 0) { throw 'Route tests failed' }
} finally { Pop-Location }
