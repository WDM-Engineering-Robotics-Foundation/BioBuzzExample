package org.firstinspires.ftc.teamcode.sensors;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;


import java.util.List;

/**
 *
 * <p>
 *      <b>Example usage:</b>
 *      <pre>{@code
 *          //-- in init --//
 *          AprilTagCamera camera = new AprilTagCamera(hardwareMap);
 *
 *          //-- in main loop --//
 *
 *          // updates the information about the camera.
 *          // This NEEDS to be called for new data to appear
 *          camera.update();
 *
 *          if (camera.seesTag(33)) { // check if the tag is visible before getting info about it
 *              // get info about the tag
 *              // !!! If the tag is not visible this will return null !!!
 *              AprilTagSingleDetection tagInfo = camera.getTag(33);
 *              // get the 3d position of the tag relative to the camera lens
 *              // !!! If tag info is null this will throw a NullPointerException !!!
 *              AprilTagPoseFtc pose = tagInfo.ftcPose;
 *          }
 *      }</pre>
 *  </p>
 * <p>
 *     Note:
 *     This class is only designed to easily access single-target tag information.
 *     For multi-tag results, or other additions, the user will need to implement that themselves.
 * </p>
 */
public class AprilTagCamera {
    //TODO
    // - Find camera position and angle relative to robot center
    // - Find acceptable angle for "tipped"
    private static final int LOWEST_TAG_ID = 30;
    private static final int HIGHEST_TAG_ID = 45;

    private static final Position CAMERA_LOCATION_ROBOT_RELATIVE = new Position(
            DistanceUnit.INCH,
            0.0, // to the right from the center of the robot
            0.0, // straight outward from the center of the robot
            0.0, // up from the center of the robot
            0L
    );

    private static final YawPitchRollAngles CAMERA_ROTATION_ROBOT_RELATIVE = new YawPitchRollAngles(
            AngleUnit.DEGREES,
            0.0, // yaw - left/right rotation
            0.0, // pitch - up/down rotation
            0.0, // roll - barrel roll rotation
            0L
    );

    public static final int[] PARK_SIDE_RED_IDS = {30,31,32,33};
    public static final int[] FLOWER_SIDE_RED_IDS = {34,35,36,37};
    public static final int[] FLOWER_SIDE_BLUE_IDS = {42,43,44,45};
    public static final int[] PARK_SIDE_BLUE_IDS = {38,39,40,41};

    public static final double TIPPED_THRESHOLD_ANGLE = 0.0;

    /**
     * Used to get vision data from camera
     */
    private AprilTagProcessor processor;

    /**
     * Used to control the "status" of the camera (on/off, streaming/paused)
     */
    private VisionPortal visionPortal;


    /**
     * List of all of the current detections
     */
    private List<AprilTagDetection> detections;

    /**
     *
     *  <p>This is an array definition</p>
     *  <p>arrays store lists of values</p>
     *  <p>get/set a value -> detectionMap[0] (0 = first element)</p>
     * <p><strong>examples:</strong></p>
     * <pre>{@code
     *
     *     // sets the THIRD value
     *     detectionMap[2] = ...;
     *     // prints the FOURTH value to the driver station
     *     telemetry.addData("array element", detectionMap[3]);
     * }</pre>
     *
     *
     *
     */
    private AprilTagSingleDetection[] detectionMap;

    /**
     * Constructor - has to run before using anything in the file, sort of an "init" for our file
     */
    public AprilTagCamera(HardwareMap hardwareMap) {
        // build our processor, you can configure it by adding .doX() inbetween the Builder() and .build()
        processor = new AprilTagProcessor.Builder()
                .setCameraPose(
                        CAMERA_LOCATION_ROBOT_RELATIVE,
                        CAMERA_ROTATION_ROBOT_RELATIVE
                )
                .build();

        // build our processor
        visionPortal = new VisionPortal.Builder()
                // set the camera this portal uses, "Webcam 1" is the default camera name
                .setCamera(hardwareMap.get(WebcamName.class,"Webcam 1"))
                // add our previously made processor to this camera portal, this will cause it to use this camera
                .addProcessor(processor)
                .build();
    }

    public void update() {
        // get all the apriltags seen by the camera, and put them in our list
        detections = processor.getDetections();
        // reset all the slots on our detectionMap
        detectionMap = new AprilTagSingleDetection[(HIGHEST_TAG_ID - LOWEST_TAG_ID) + 1];
        // go through every item in the list and perform an "action" on it
        for (AprilTagDetection detection : detections) {
            // check if the detection is of a single tag
            if (detection instanceof AprilTagSingleDetection) {
                // treat the detection like a single tag detection
                AprilTagSingleDetection singleDetection = (AprilTagSingleDetection) detection;
                // set the slot at id - 20 to this detection variable
                detectionMap[singleDetection.id - LOWEST_TAG_ID] = singleDetection;
            }
        }
    }

    /**
     * Check if the tag is visible
     */
    public boolean seesTag(int id) {
        return detectionMap[id-LOWEST_TAG_ID] != null;
    }

    public boolean seesAnyOf(int... ids) {

        for (int id : ids) {
            if (seesTag(id)) return true;
        }
        return false;
    }

    public boolean isSideUp(int[] tags) {
        double sum = 0;
        double count = 0;
        for (int tag : tags) {
            if (seesTag(tag)) {
                count++;
                AprilTagSingleDetection tagInfo = getTag(tag);
                AprilTagPoseFtc tagPose = tagInfo.ftcPose;
                sum += tagPose.pitch;
            }
            // otherwise do nothing
        }
        // average
        return (sum/count) >= TIPPED_THRESHOLD_ANGLE;
    }

    public AprilTagSingleDetection getTag(int id) {
        return detectionMap[id-LOWEST_TAG_ID];

    }

    public List<AprilTagDetection> getAllDetections() {
        return detections;
    }


}

