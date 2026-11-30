package org.firstinspires.ftc.teamcode.sim;

import org.codeblooded.driverstation.DriverStationConnection;
import org.codeblooded.driverstation.DriverStationWindow;
import org.codeblooded.driverstation.packets.KeyPacket;

import javax.swing.JButton;
import javax.swing.JFrame;
import javax.swing.JMenuBar;
import javax.swing.JOptionPane;
import javax.swing.SwingUtilities;
import java.awt.Desktop;
import java.awt.event.WindowAdapter;
import java.awt.event.WindowEvent;
import java.io.IOException;
import java.lang.reflect.Field;
import java.net.URI;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.Optional;
import java.util.Set;

public final class DriverStationReplay {
    public static void main(String[] args) {
        int port = args.length == 0 ? 8080 : Integer.parseInt(args[0]);
        SwingUtilities.invokeLater(() -> {
            DriverStationWindow station = new DriverStationWindow(port);
            releaseKeyboardOnFocusLoss(station);
            addReplayButton(station, Paths.get("TeamCode", "sim-logs").toAbsolutePath());
        });
    }

    @SuppressWarnings("unchecked")
    private static void releaseKeyboardOnFocusLoss(DriverStationWindow station) {
        try {
            // The bundled FTCodeSim window owns the set used to filter repeated key presses.
            Field pressedKeys = DriverStationWindow.class.getDeclaredField("pressedKeys");
            Field connection = DriverStationWindow.class.getDeclaredField("connection");
            pressedKeys.setAccessible(true);
            connection.setAccessible(true);
            DriverStationConnection packets = (DriverStationConnection) connection.get(station);
            DriverStationKeyboard keyboard = new DriverStationKeyboard(
                    (Set<Integer>) pressedKeys.get(station), key -> packets.send(new KeyPacket(key, false)));
            station.addWindowFocusListener(new WindowAdapter() {
                @Override public void windowLostFocus(WindowEvent event) { keyboard.releaseAll(); }
            });
        } catch (ReflectiveOperationException failure) {
            throw new IllegalStateException("Could not wire keyboard focus handling to FTCodeSim.", failure);
        }
    }

    private static void addReplayButton(JFrame station, Path logDirectory) {
        JButton replay = new JButton("Open Last Auto");
        replay.setFocusable(false);
        replay.setToolTipText("Open the latest saved autonomous run in AdvantageScope");
        replay.addActionListener(event -> openLastAuto(station, logDirectory));
        JMenuBar bar = new JMenuBar();
        bar.add(replay);
        station.setJMenuBar(bar);
        station.revalidate();
    }

    private static void openLastAuto(JFrame station, Path directory) {
        try {
            Optional<Path> auto = AutoRecordings.latest(directory);
            if (!auto.isPresent()) {
                JOptionPane.showMessageDialog(station, "Run and stop Biobuzz Auto to save a recording.",
                        "No Auto Recording", JOptionPane.INFORMATION_MESSAGE);
                return;
            }

            Path log = auto.get();
            Path replay = AutoRecordings.prepareReplay(log);
            try {
                openReplay(replay);
            } catch (IOException | UnsupportedOperationException error) {
                Object[] options = {"Show Log", "Get AdvantageScope", "Close"};
                int choice = JOptionPane.showOptionDialog(station,
                        "Install AdvantageScope to replay " + log.getFileName() + ".",
                        "Could Not Open Replay", JOptionPane.DEFAULT_OPTION, JOptionPane.INFORMATION_MESSAGE,
                        null, options, options[0]);
                if (choice == 0) {
                    Desktop desktop = Desktop.getDesktop();
                    if (desktop.isSupported(Desktop.Action.BROWSE_FILE_DIR)) {
                        desktop.browseFileDirectory(log.toFile());
                    } else {
                        desktop.open(directory.toFile());
                    }
                } else if (choice == 1) {
                    Desktop.getDesktop().browse(URI.create("https://docs.advantagescope.org/overview/installation/"));
                }
            }
        } catch (IOException | UnsupportedOperationException error) {
            JOptionPane.showMessageDialog(station, error.getMessage(), "Could Not Open Auto Log",
                    JOptionPane.ERROR_MESSAGE);
        }
    }

    private static void openReplay(Path log) throws IOException {
        String localAppData = System.getenv("LOCALAPPDATA");
        String programFiles = System.getenv("ProgramFiles");
        if (localAppData != null && openWithAdvantageScope(Paths.get(localAppData, "Programs"), log)) return;
        if (programFiles != null && openWithAdvantageScope(Paths.get(programFiles), log)) return;
        Desktop.getDesktop().open(log.toFile());
    }

    private static boolean openWithAdvantageScope(Path installRoot, Path log) throws IOException {
        Path executable = installRoot.resolve("AdvantageScope").resolve("AdvantageScope.exe");
        if (!Files.isRegularFile(executable)) return false;
        AdvantageScopeReplay.open(executable, log);
        return true;
    }
}
