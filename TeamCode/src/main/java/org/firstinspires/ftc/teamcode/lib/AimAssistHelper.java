package org.firstinspires.ftc.teamcode.lib;

import org.hipparchus.geometry.euclidean.threed.Vector3D;

public class AimAssistHelper {
    // Everything in m(SI)
    private static double GRAVITY = 9.81d;
    private static double AIR_DENSITY = 1.225;
    private static double GOAL_HEIGHT = 2d;
    private static double POLLEN_DIAMETER = 0.05;
    private static double NECTAR_DIAMETER = 0.03;
    private static double POLLEN_MASS = 0.05;
    private static double NECTAR_MASS = 0.03;
    public static Trajectory[] getTrajectory(Vector3D robotPos, Vector3D target, ElementType type){
        Vector3D delta = target.add(robotPos.negate());
        double projectileDiameter = type == ElementType.POLLEN ? POLLEN_DIAMETER : NECTAR_DIAMETER;
        double surfaceArea = Math.PI * projectileDiameter * projectileDiameter / 4;
        return null;
    }
    public enum ElementType{
        POLLEN,
        NECTAR
    }
    public static final class Trajectory {
        private final double power;
        private final double angle;
        public Trajectory(double power, double angle) {
            this.power = power;
            this.angle = angle;
        }

        public double power() {
            return power;
        }

        public double angle() {
            return angle;
        }

        @Override
        public String toString() {
            return "Trajectory[" +
                    "power=" + power + ", " +
                    "angle=" + angle + ']';
        }
    }
}
