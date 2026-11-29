package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.api.Paths
import org.firstinspires.ftc.teamcode.pathing.ParkTiming
import com.pedropathing.follower.Follower
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.infinite
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitMs
import com.pedropathing.ivy.groups.Groups.parallel
import com.pedropathing.ivy.groups.Groups.race
import com.pedropathing.ivy.groups.Groups.sequential
import com.pedropathing.ivy.pedro.PedroCommands.follow
import com.pedropathing.paths.Path
import dev.nextftc.units.degrees
import dev.nextftc.units.milliseconds
import dev.nextftc.units.rpm
import org.firstinspires.ftc.teamcode.AllianceColor
import org.firstinspires.ftc.teamcode.BioBuzzConstants
import org.firstinspires.ftc.teamcode.RobotData
import org.firstinspires.ftc.teamcode.robot.BiobuzzRobot
import org.firstinspires.ftc.teamcode.followWithTimeout
import org.firstinspires.ftc.teamcode.withTimeout

class HiveUpAuto(
  val follower: Follower,
  private val allianceColor: AllianceColor,
  val robot: BiobuzzRobot,
  private val useRustProjection: Boolean,
  private val parkTiming: ParkTiming,
) : AutoProgram {

  private val parkRoute = HiveUpPark(allianceColor)
  private val start = parkRoute.poses.of(32.0, BioBuzzConstants.robotWidth / 2, 180.0)
  private val gardenEndCoord = parkRoute.start

  fun driveToGarden(): Path = Paths.line(
    start, gardenEndCoord
  ).linear(start, gardenEndCoord)

  fun park(): Path = parkRoute.path(useRustProjection, parkTiming)

  init {
    // Set starting pose
    println("Setting pedro starting pose: $start")
    follower.setPose(start)
  }

  override fun createAuto(): Command {
    val parkPath = park()
    val configuration = parkRoute.configuration(parkPath, useRustProjection, "hiveup")
    return race(
      sequential(
      instant {
        println("new current turret angle ${robot.shooter.totalTurretAngle}")
        robot.shooter.setTurretAngle(120.0.degrees)
        robot.shooter.setShooterVelocity(2400.0.rpm)
      }, waitMs(3000.0), robot.autoShoot(), parallel(
        instant {
          robot.shooter.setTurretAngle(135.0.degrees)
          robot.shooter.setShooterVelocity(2500.0.rpm)
        },
        sequential(
          follower.followWithTimeout(driveToGarden(), 2000.0.milliseconds),
          waitMs(500.0),
        ),
        robot.autoIntake().withTimeout(2000.0.milliseconds),
      ),
      instant { parkTiming.begin(parkPath.endPose(), configuration) },
      follow(follower, parkPath),

      instant {
        parkTiming.finish(follower.pose(), true)
        stopFollower()
        parkTiming.report()
        println("Autonomous drivetrain stopped")
      }), infinite {
      val start = parkTiming.beginUpdate()
      follower.update()
      parkTiming.endUpdate(start)
      RobotData.pose = follower.pose()
    })
  }

  private fun stopFollower() {
    follower.stop()
    follower.update()

    RobotData.pose = follower.pose()
  }
}
