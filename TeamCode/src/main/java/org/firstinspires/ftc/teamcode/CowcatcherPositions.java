package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.StringReader;
import java.io.StringWriter;
import java.util.Properties;

/**
 * The cowcatcher's up/down positions for each servo, saved in a file on the Control Hub
 * (FIRST/settings/cowcatcher.txt), so they survive restarts and redeploys.
 * The Cowcatcher Tuner saves them; any OpMode can load them with CowcatcherPositions.load().
 * If the file doesn't exist yet, the DEFAULT values below are used.
 */
public final class CowcatcherPositions {

    // used until you save real positions from the Cowcatcher Tuner
    static final double DEFAULT_LEFT_UP = 0.5;
    static final double DEFAULT_LEFT_DOWN = 0.5;
    static final double DEFAULT_RIGHT_UP = 0.5;
    static final double DEFAULT_RIGHT_DOWN = 0.5;

    public double leftUp = DEFAULT_LEFT_UP, leftDown = DEFAULT_LEFT_DOWN;
    public double rightUp = DEFAULT_RIGHT_UP, rightDown = DEFAULT_RIGHT_DOWN;
    public boolean fromFile = false;

    private static File file() {
        return AppUtil.getInstance().getSettingsFile("cowcatcher.txt");
    }

    public static CowcatcherPositions load() {
        CowcatcherPositions p = new CowcatcherPositions();
        File f = file();
        if (!f.exists()) return p;
        try {
            Properties props = new Properties();
            props.load(new StringReader(ReadWriteFile.readFile(f)));
            p.leftUp = Double.parseDouble(props.getProperty("leftUp", "" + DEFAULT_LEFT_UP));
            p.leftDown = Double.parseDouble(props.getProperty("leftDown", "" + DEFAULT_LEFT_DOWN));
            p.rightUp = Double.parseDouble(props.getProperty("rightUp", "" + DEFAULT_RIGHT_UP));
            p.rightDown = Double.parseDouble(props.getProperty("rightDown", "" + DEFAULT_RIGHT_DOWN));
            p.fromFile = true;
        } catch (Exception e) {
            p = new CowcatcherPositions(); // unreadable file: fall back to the defaults
        }
        return p;
    }

    /** Writes all four positions to the file. Returns false if it couldn't. */
    public boolean save() {
        try {
            Properties props = new Properties();
            props.setProperty("leftUp", "" + leftUp);
            props.setProperty("leftDown", "" + leftDown);
            props.setProperty("rightUp", "" + rightUp);
            props.setProperty("rightDown", "" + rightDown);
            StringWriter out = new StringWriter();
            props.store(out, "Cowcatcher positions, saved by the Cowcatcher Tuner");
            ReadWriteFile.writeFile(file(), out.toString());
            fromFile = true;
            return true;
        } catch (Exception e) {
            return false;
        }
    }
}
