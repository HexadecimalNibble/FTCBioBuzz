plugins {
  alias(libs.plugins.android.application)
  alias(libs.plugins.kotlin.android)
}

// Official FTC application configuration
apply(from = "../build.common.gradle")

// Official FTC SDK dependencies
apply(from = "../build.dependencies.gradle")

android {
  namespace = "org.firstinspires.ftc.teamcode"

  testOptions.unitTests.isReturnDefaultValues = true

  packaging {
    jniLibs {
      useLegacyPackaging = true
    }
  }
}

kotlin {
  compilerOptions {
    jvmTarget.set(
      org.jetbrains.kotlin.gradle.dsl.JvmTarget.JVM_1_8
    )
  }
}

dependencies {
  // Local FTC SDK module
  implementation(project(":FtcRobotController"))

  // BlazeFTC
  implementation(libs.blaze.ftc)
  implementation(libs.blaze.ftc.pedro)

  implementation(libs.sloth)

  implementation(libs.bundles.pedro)
  implementation(libs.nextftc.robot)

  implementation(libs.panels)

  // Kotlin reflection
  implementation(libs.kotlin.reflect)

  testImplementation("junit:junit:4.13.2")
  testImplementation("org.mockito:mockito-subclass:5.18.0")
}

tasks.withType<Test>().configureEach {
  systemProperty("biobuzz.interactiveSim", providers.gradleProperty("interactiveSim").isPresent)
  systemProperty("biobuzz.simAutoScope", providers.gradleProperty("simAutoScope").isPresent)
  systemProperty("biobuzz.simMovingShot", providers.gradleProperty("simMovingShot").isPresent)
  systemProperty("biobuzz.simBatteryVoltage", providers.gradleProperty("simBatteryVoltage").getOrElse("13.0"))
  systemProperty("biobuzz.simVoltageTraceDir", providers.gradleProperty("simVoltageTraceDir").getOrElse(""))
  systemProperty("biobuzz.simFlywheelShotDropRpm", providers.gradleProperty("simFlywheelShotDropRpm").getOrElse("0.0"))
  systemProperty("biobuzz.simBlockerTravelSeconds", providers.gradleProperty("simBlockerTravelSeconds").getOrElse("0.08"))
  systemProperty("biobuzz.simBallisticShot", providers.gradleProperty("simBallisticShot").getOrElse(""))
  systemProperty("biobuzz.simFieldBalls", providers.gradleProperty("simFieldBalls").getOrElse(""))
  systemProperty("biobuzz.simDisconnectedDriveMotors", providers.gradleProperty("simDisconnectedDriveMotors").getOrElse(""))
  systemProperty("biobuzz.exportDriveTrace", providers.gradleProperty("exportSimDriveTrace").isPresent)
  systemProperty("biobuzz.exportFlywheelTrace", providers.gradleProperty("exportSimFlywheelTrace").isPresent)
  if (providers.gradleProperty("exportSimDriveTrace").isPresent ||
    providers.gradleProperty("exportSimFlywheelTrace").isPresent) {
    val traceDirectory = layout.buildDirectory.dir("sim-calibration")
    systemProperty("biobuzz.driveTraceDirectory", traceDirectory.get().asFile.absolutePath)
    outputs.dir(traceDirectory)
    providers.gradleProperty("simVoltageTraceDir").orNull?.takeIf { it.isNotBlank() }?.let { inputs.dir(file(it)) }
  }
  testLogging.showStandardStreams = providers.gradleProperty("interactiveSim").isPresent
}

apply(from = "pedro-native.gradle")
apply(from = "driver-station.gradle")
