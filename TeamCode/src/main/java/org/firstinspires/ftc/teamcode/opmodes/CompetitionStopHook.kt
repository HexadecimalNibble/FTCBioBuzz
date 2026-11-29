package org.firstinspires.ftc.teamcode.opmodes

import dev.nextftc.robot.opmode.NextOpMode
import dev.nextftc.robot.opmode.OpModeHook

/** NextFTC calls afterEnd even when an exception skips the OpMode's normal end callback. */
internal class CompetitionStopHook : OpModeHook {
  private var mode: NextOpMode? = null
  private var stopped = false

  override fun afterConstruction(opMode: NextOpMode) {
    mode = opMode
  }

  fun stopOnce(stop: () -> Unit) {
    if (stopped) return
    stopped = true
    stop()
  }

  override fun afterEnd() {
    val opMode = mode
    mode = null
    if (!stopped) opMode?.end()
  }
}
