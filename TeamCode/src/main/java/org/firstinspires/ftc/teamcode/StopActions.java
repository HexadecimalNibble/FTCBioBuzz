package org.firstinspires.ftc.teamcode;

/** Attempts independent shutdown actions and keeps the first failure as the reported cause. */
public final class StopActions {
    private StopActions() {}

    public static void runAll(Runnable... actions) {
        runAfterFailure(null, actions);
    }

    public static void runAfterFailure(Throwable first, Runnable... actions) {
        Throwable failure = first;
        for (Runnable action : actions) {
            try {
                action.run();
            } catch (RuntimeException | Error error) {
                if (failure == null) failure = error;
                else if (failure != error) failure.addSuppressed(error);
            }
        }
        if (failure instanceof RuntimeException) throw (RuntimeException) failure;
        if (failure instanceof Error) throw (Error) failure;
        if (failure != null) throw new IllegalStateException("Shutdown failed", failure);
    }
}
