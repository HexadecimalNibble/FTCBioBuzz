param([string]$Jdk = $env:JAVA_HOME)

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$native = Join-Path $root 'native'
$javaSource = Join-Path $root 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pathing'
$javac = if ($Jdk) { Join-Path $Jdk 'bin/javac.exe' } else { 'javac' }
$java = if ($Jdk) { Join-Path $Jdk 'bin/java.exe' } else { 'java' }

cargo build --manifest-path (Join-Path $native 'Cargo.toml') --locked -p pedro-android
if ($LASTEXITCODE) { throw "Host native build failed" }

$classes = Join-Path $native 'target/jni-smoke'
New-Item -ItemType Directory -Force $classes | Out-Null
& $javac -d $classes (Join-Path $root 'TeamCode/src/main/java/org/ftcbiobuzz/pedro/PedroNativeLibrary.java') (Join-Path $javaSource 'NativeFollower.java') (Join-Path $javaSource 'PathBuilder.java') (Join-Path $javaSource 'ForesightTuning.java') (Join-Path $PSScriptRoot 'NativeSmoke.java')
if ($LASTEXITCODE) { throw "Java smoke compilation failed" }

& $java "-Djava.library.path=$(Join-Path $native 'target/debug')" -cp $classes NativeSmoke
if ($LASTEXITCODE) { throw "JNI smoke failed" }
