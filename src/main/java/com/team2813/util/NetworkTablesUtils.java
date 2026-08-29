package com.team2813.util;

import edu.wpi.first.networktables.NetworkTable;

/**
 * Some helper methods for working with NetworkTables
 */
public class NetworkTablesUtils {

    /**
     *  Parses the name of the subsystem from a given NetworkTable instance.
     * @param subsystemNetworkTable A reference to the subsystem NetworkTable.
     * @return The right most "folder" in the path, in this case, it will be the name of the subsystem.
     */
    public static String getSubsystemNameFromNetworkTable(NetworkTable subsystemNetworkTable) {
        /*
         The NetworkTable path has the "folders" separated by forward slashes, so we can split it into an array.
         Then we can grab the last entry in the array.
         */
        String[] elevatorNetworkTablePath = subsystemNetworkTable.getPath().split("/");
        return elevatorNetworkTablePath[elevatorNetworkTablePath.length-1];
        // Todo: add unit tests for this method.
    }
}
