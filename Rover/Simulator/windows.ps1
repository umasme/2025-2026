[CmdletBinding()]
param(
    [ValidateSet('run', 'test', 'package')]
    [string] $Action = 'run'
)

$ErrorActionPreference = 'Stop'

function Invoke-SimulatorTool {
    $tool = $args[0]
    $parameters = $args[1..($args.Count - 1)]
    & $tool @parameters
    if ($LASTEXITCODE -ne 0) {
        throw "$tool failed with exit code $LASTEXITCODE"
    }
}

$previousPython = $env:LUNA_PYTHON
$previousBackend = $env:LUNA_BACKEND
Push-Location $PSScriptRoot
try {
    if ($env:OS -eq 'Windows_NT') {
        $python = Join-Path $PSScriptRoot '.venv\Scripts\python.exe'
        if (-not (Test-Path -LiteralPath $python)) {
            Invoke-SimulatorTool py '-3.12' -m venv .venv
        }
    } elseif ($Action -eq 'test') {
        $python = Join-Path $PSScriptRoot '.venv/bin/python'
        if (-not (Test-Path -LiteralPath $python)) {
            Invoke-SimulatorTool python3.12 -m venv .venv
        }
    } else {
        throw 'Windows is required to run or package the desktop app.'
    }
    $env:LUNA_PYTHON = $python
    $env:LUNA_BACKEND = Join-Path $PSScriptRoot 'backend\server.py'
    Invoke-SimulatorTool $python -m pip install -r backend/requirements.txt
    $adapter = Join-Path $PSScriptRoot 'adapter/target'
    $manifest = Join-Path $PSScriptRoot 'adapter/Cargo.toml'
    if ($Action -eq 'run' -and -not (Get-Command cargo -ErrorAction SilentlyContinue)) {
        Write-Warning 'Rust was not found. Only Phase 1 is available unless the adapter is already built.'
    } else {
        Invoke-SimulatorTool cargo build --manifest-path $manifest --target-dir $adapter --release --locked
    }
    if ($Action -ne 'run') {
        Invoke-SimulatorTool cargo test --manifest-path $manifest --target-dir $adapter --release --locked
        Invoke-SimulatorTool $python -m pip install 'pytest==8.4.2'
        Invoke-SimulatorTool $python -m pytest -q backend
    }

    Push-Location frontend
    try {
        Invoke-SimulatorTool flutter pub get
        if ($Action -eq 'run') {
            Invoke-SimulatorTool flutter run -d windows
        } else {
            Invoke-SimulatorTool flutter analyze --no-pub
            Invoke-SimulatorTool flutter test --no-pub
            if ($Action -eq 'package') {
                Invoke-SimulatorTool flutter build windows --release --no-pub
            }
        }
    } finally {
        Pop-Location
    }

    if ($Action -eq 'package') {
        Invoke-SimulatorTool $python -m pip install 'pyinstaller==6.16.0'
        # Keep stdio available for the private pipes opened by the Flutter process.
        $stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
        $stage = Join-Path $PSScriptRoot "dist\Lunabotics-$stamp"
        $engine = Join-Path $PSScriptRoot "build\worker-$stamp"
        $release = 'frontend\build\windows\x64\runner\Release'
        if (-not (Test-Path "$release\lunar_sim.exe")) {
            throw "Windows x64 runner missing from $release"
        }
        New-Item -ItemType Directory -Path $stage | Out-Null
        Copy-Item -Path "$release\*" -Destination $stage -Recurse
        Invoke-SimulatorTool $python -m PyInstaller --clean --onedir --console --name RoverSimulationEngine --distpath $engine backend\server.py
        Move-Item -LiteralPath "$engine\RoverSimulationEngine" -Destination "$stage\backend"
        Copy-Item -LiteralPath "$adapter\release\umrs-sim.exe" -Destination "$stage\backend"
        # Run the packaged pair over the same pipes as Flutter, outside the source tree.
        Push-Location $engine
        try {
            Invoke-SimulatorTool $python "$PSScriptRoot\examples\check_worker.py" "$stage\backend\RoverSimulationEngine.exe"
        } finally {
            Pop-Location
        }
        Compress-Archive -Path "$stage\*" -DestinationPath "$stage.zip"
        Write-Host "Windows build ready at $stage.zip"
    }
} finally {
    $env:LUNA_PYTHON = $previousPython
    $env:LUNA_BACKEND = $previousBackend
    Pop-Location
}
