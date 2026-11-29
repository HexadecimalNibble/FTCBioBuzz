package org.firstinspires.ftc.teamcode

import com.pedropathing.follower.Follower
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.behaviors.EndCondition
import com.pedropathing.ivy.commands.Commands.waitMs
import com.pedropathing.ivy.pedro.PedroCommands.follow
import com.pedropathing.paths.Path
import dev.nextftc.units.Milliseconds
import dev.nextftc.units.measuretypes.Time

fun Command.withTimeout(timeout: Time): Command = this.raceWith(waitMs(timeout.into(Milliseconds)))
fun Follower.followWithTimeout(path: Path, timeout: Time): Command =
  follow(this, path)
    .setEnd { condition -> if (condition == EndCondition.INTERRUPTED) stop() }
    .withTimeout(timeout)
