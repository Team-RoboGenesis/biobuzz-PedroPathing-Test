package org.firstinspires.ftc.teamcode.TeleOp;

import android.content.Context;
import android.os.Environment;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.io.RandomAccessFile;

/*
This is a SD card manipulator for FTC vibe coded by team #26235 robogenisis

how to use:

init: FileUtil.init(hardwareMap.appContext, filePath);
note: this will remove any problematic characters in the file name  (\, /, :, *, ?, ", <, >, |)

reading: FileUtil.readRange(starting byte, ending byte);
appending: FileUtil.appendLine(String);
writing from an index: FileUtil.writeStringAtIndex(String, starting byte);
truncating writing from an index: FileUtil.overwriteFromIndex(String, starting byte);
changing the target file: Fileutil.setTxtFileName(newPath)
getting current file path: Fileutil.getFilePath()
*/

public class fileUtil {

    private static Context context;
    private static String fileName = "sd_log.txt"; // default fallback

    // initialize with custom file name
    public static void init(Context ctx, String fileName) {
        context = ctx;

        // remove all problematic characters (\, /, :, *, ?, ", <, >, |)
        fileName = fileName.replaceAll("[\\\\/:*?\"<>|\\x00-\\x1F]", "");

        // Ensure it ends with .txt
        if (!fileName.endsWith(".txt")) {
            fileName = fileName + ".txt";
        }

        fileUtil.fileName = fileName;
    }

    // change target file name
    public static void setTxtFileName(String newFileName) {
        init(context, newFileName);
    }

    // get file (uses chosen name)
    private static File getFile() throws IOException {
        if (context == null) {
            throw new IllegalStateException("FileUtil not initialized");
        }

        File[] dirs = context.getExternalFilesDirs(null);
        File targetDir = null;

        for (File dir : dirs) {
            // check for an SD card specifically
            if (dir != null && Environment.isExternalStorageRemovable(dir)) {
                targetDir = dir;
                break;
            }
        }

//        if (targetDir == null) {
//            throw new IOException("SD card not found");
//        } uncomment if you need it to error

        File file = new File(targetDir, fileName);

        if (!file.exists()) {
            file.createNewFile();
        }

        return file;
    }

    // get file path for telemetry
    public static String getFilePath() throws IOException {
        return getFile().getAbsolutePath();
    }

    // append line to file
    public static void appendLine(String line) {
        try {
            FileWriter writer = new FileWriter(getFile(), true);
            writer.write(line + "\n");
            writer.close();
        } catch (IOException e) {
            e.printStackTrace();
        }
    }

    // read specified range of file
    public static String readRange(long startIndex, long endIndex) {
        try (RandomAccessFile raf = new RandomAccessFile(getFile(), "r")) {

            long fileLength = raf.length();

            if (startIndex >= fileLength) return "";
            if (endIndex > fileLength) endIndex = fileLength;
            if (endIndex < startIndex) return "";

            int length = (int)(endIndex - startIndex);
            byte[] buffer = new byte[length];

            raf.seek(startIndex);
            raf.readFully(buffer);

            return new String(buffer);

        } catch (IOException e) {
            e.printStackTrace();
            return "";
        }
    }

    // write at index
    public static void writeStringAtIndex(String data, long index) {
        try (RandomAccessFile raf = new RandomAccessFile(getFile(), "rw")) {
            raf.seek(index);
            raf.write(data.getBytes());
        } catch (IOException e) {
            e.printStackTrace();
        }
    }

    // overwrite from index
    public static void overwriteFromIndex(String data, long index) {
        try (RandomAccessFile raf = new RandomAccessFile(getFile(), "rw")) {

            long fileLength = raf.length();
            if (index > fileLength) {
                index = fileLength;
            }

            raf.setLength(index);
            raf.seek(index);
            raf.write(data.getBytes());

        } catch (IOException e) {
            e.printStackTrace();
        }
    }
}