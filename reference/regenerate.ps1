param(
    [Parameter(Mandatory = $true)][string]$PedroRepository,
    [string]$Jdk = $env:JAVA_HOME,
    [switch]$Benchmark,
    [switch]$ProjectionSmoke
)

$ErrorActionPreference = 'Stop'
$revision = 'cf4be31449a8963af3a7ce7951de09fd163bbb3d'
$work = (New-Item -ItemType Directory (Join-Path $env:TEMP ("pedro-reference-" + [guid]::NewGuid()))).FullName
$javac = if ($Jdk) { Join-Path $Jdk 'bin/javac.exe' } else { 'javac' }
$java = if ($Jdk) { Join-Path $Jdk 'bin/java.exe' } else { 'java' }
$archive = Join-Path $work 'source.zip'
git -C $PedroRepository archive --format=zip "--output=$archive" $revision core/src/main/java
if ($LASTEXITCODE) { throw "Could not export the pinned Pedro source" }
tar -xf $archive -C $work
if ($LASTEXITCODE) { throw "Could not expand the Pedro source archive" }
$classes = (New-Item -ItemType Directory (Join-Path $work 'classes')).FullName
$sources = @(Get-ChildItem (Join-Path $work 'core/src/main/java') -Recurse -Filter '*.java' |
    ForEach-Object { $_.FullName })
$sources += Join-Path $PSScriptRoot 'PedroOracle.java'
& $javac -encoding UTF-8 -d $classes @sources
if ($LASTEXITCODE) { throw "Java oracle compilation failed" }
$rows = & $java -cp $classes PedroOracle
if ($LASTEXITCODE) { throw "Java oracle execution failed" }
$output = Join-Path $PSScriptRoot '../native/pedro-core/tests/fixtures/pedro-3.0.2.csv'
New-Item -ItemType Directory -Force (Split-Path $output) | Out-Null
$rows | Set-Content -Encoding ASCII $output
if ($Benchmark) {
    & $java -cp $classes PedroOracle --benchmark
    if ($LASTEXITCODE) { throw "Java benchmark failed" }
    $manifest = Join-Path $PSScriptRoot '../native/Cargo.toml'
    cargo test --manifest-path $manifest --release --locked -p pedro-core --test follower -- --ignored --nocapture
    if ($LASTEXITCODE) { throw "Rust benchmark failed" }
}

if ($ProjectionSmoke) {
    $root = Join-Path $PSScriptRoot '..'
    $manifest = Join-Path $root 'native/Cargo.toml'
    rtk cargo build --manifest-path $manifest --locked -p pedro-android
    if ($LASTEXITCODE) { throw "Host native build failed" }
    $bridge = Join-Path $root 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pathing/RustPaths.java'
    & $javac -cp $classes -d $classes $bridge (Join-Path $root 'TeamCode/src/main/java/org/ftcbiobuzz/pedro/PedroNativeLibrary.java') (Join-Path $PSScriptRoot 'ProjectionSmoke.java')
    if ($LASTEXITCODE) { throw "Projection smoke compilation failed" }
    $libs = (Resolve-Path (Join-Path $root 'native/target/debug')).Path
    & $java -cp $classes ProjectionSmoke $libs
    if ($LASTEXITCODE) { throw "Projection smoke failed" }
    & $java -cp $classes ProjectionSmoke (Join-Path $classes 'missing-native-libraries') fallback
    if ($LASTEXITCODE) { throw "Projection fallback smoke failed" }
}
