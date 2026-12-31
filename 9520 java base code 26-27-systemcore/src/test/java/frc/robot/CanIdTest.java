package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import java.io.File;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import org.junit.jupiter.api.Test;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;

import frc.robot.generated.TunerConstants;

/**
 * Team rules: the swerve is on one of the Systemcore's built-in CAN ports
 * ("can_s0" to "can_s4") or our CANivore ("CANivore 9520"), and
 * every CAN ID on this robot is between 0 and 13. Fails the build if
 * TunerConstants or the Tuner X project (tuner-project.json) uses anything else,
 * or if two devices of the same type share an ID (TalonFX, CANcoder and Pigeon
 * each have their own ID range, so a TalonFX and a CANcoder may share one).
 *
 * If this fails after regenerating TunerConstants from Tuner X, fix the device's
 * ID in Tuner X (on the robot and in the project), then regenerate.
 */
class CanIdTest {
    static final int kMaxCanId = 13;

    /** Every `k...Id` int constant in TunerConstants, by name. */
    private static Map<String, Integer> tunerConstantIds() throws Exception {
        Map<String, Integer> ids = new HashMap<>();
        for (Field f : TunerConstants.class.getDeclaredFields()) {
            if (f.getType() == int.class && Modifier.isStatic(f.getModifiers()) && f.getName().matches("k\\w*Id")) {
                f.setAccessible(true);
                ids.put(f.getName(), f.getInt(null));
            }
        }
        return ids;
    }

    @Test
    void tunerConstantsIdsAreAtMost13() throws Exception {
        Map<String, Integer> ids = tunerConstantIds();
        assertEquals(13, ids.size(), "expected 12 swerve devices + the Pigeon, found " + ids.keySet());
        for (var e : ids.entrySet()) {
            int id = e.getValue();
            assertTrue(id >= 0 && id <= kMaxCanId, e.getKey() + " = " + id + " (CAN IDs must be 0.." + kMaxCanId + ")");
        }
    }

    @Test
    void noTwoDevicesOfTheSameTypeShareAnId() throws Exception {
        Map<String, List<String>> byTypeAndId = new HashMap<>();
        for (var e : tunerConstantIds().entrySet()) {
            String name = e.getKey();
            String type = name.endsWith("EncoderId") ? "CANcoder" : name.endsWith("MotorId") ? "TalonFX" : "Pigeon2";
            byTypeAndId.computeIfAbsent(type + " " + e.getValue(), k -> new ArrayList<>()).add(name);
        }
        for (var e : byTypeAndId.entrySet()) {
            assertEquals(1, e.getValue().size(), "Duplicate " + e.getKey() + ": " + e.getValue());
        }
    }

    /** Team rule: a built-in Systemcore CAN port, or our CANivore (see TunerConstants). */
    @Test
    void devicesAreOnAKnownCanBus() {
        String bus = TunerConstants.kCANBus.getName();
        assertTrue(bus.matches("can_s[0-4]") || bus.equals("CANivore 9520"),
            "TunerConstants.kCANBus is \"" + bus + "\": use CanPorts.S0 to S4 or \"CANivore 9520\".");
    }

    @Test
    void tunerProjectIdsAreAtMost13() throws Exception {
        JsonNode root = new ObjectMapper().readTree(new File("tuner-project.json"));
        List<String> problems = new ArrayList<>();
        check(root, "", problems);
        assertTrue(problems.isEmpty(), "tuner-project.json: " + problems);
    }

    /** Every "Id" / "Validated...Id" number anywhere in the Tuner X project. */
    private static void check(JsonNode node, String path, List<String> problems) {
        if (node.isObject()) {
            node.properties().forEach(e -> {
                String key = e.getKey();
                JsonNode v = e.getValue();
                if (v.isInt() && (key.equals("Id") || key.matches("Validated\\w*Id"))) {
                    int id = v.asInt();
                    if (id < 0 || id > kMaxCanId) problems.add(path + "." + key + " = " + id);
                } else {
                    check(v, path + "." + key, problems);
                }
            });
        } else if (node.isArray()) {
            for (int i = 0; i < node.size(); i++) check(node.get(i), path + "[" + i + "]", problems);
        }
    }
}
