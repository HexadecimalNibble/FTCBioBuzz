package org.firstinspires.ftc.teamcode.sim;

import java.util.Set;
import java.util.function.IntConsumer;

final class DriverStationKeyboard {
    private final Set<Integer> pressedKeys;
    private final IntConsumer releaseKey;

    DriverStationKeyboard(Set<Integer> pressedKeys, IntConsumer releaseKey) {
        this.pressedKeys = pressedKeys;
        this.releaseKey = releaseKey;
    }

    void releaseAll() {
        // Both the stock keyboard dispatcher and this listener run on the Swing event thread.
        Set<Integer> keysToRelease = Set.copyOf(pressedKeys);
        pressedKeys.clear();
        for (int key : keysToRelease) releaseKey.accept(key);
    }
}
