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

  testImplementation("org.codeblooded.ftcodesim:ftcodesim:0.3.1-beta") {
    // FTCodeSim launches its own Driver Station jar, which already bundles Jamepad.
    exclude(group = "com.github.WilliamAHartman", module = "Jamepad")
  }
  testImplementation("junit:junit:4.13.2")
  testImplementation("org.mockito:mockito-subclass:5.18.0")
}

tasks.withType<Test>().configureEach {
  systemProperty("biobuzz.interactiveSim", providers.gradleProperty("interactiveSim").isPresent)
  systemProperty("biobuzz.simAutoScope", providers.gradleProperty("simAutoScope").isPresent)
  testLogging.showStandardStreams = providers.gradleProperty("interactiveSim").isPresent
}

apply(from = "pedro-native.gradle")
