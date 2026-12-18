package android.media;

import android.content.Context;
import android.net.Uri;

/**
 * Android's media scanner, which the SDK asks to index each file it creates so a computer sees it over USB. A desktop
 * robot controller's files are ordinary files the computer already sees, and there is no media index, so a scan does
 * nothing but tell the listener, at once, that each file has no content address.
 */
public final class MediaScannerConnection {

    private MediaScannerConnection() {}

    /** What is told when a file has been scanned. */
    public interface OnScanCompletedListener {
        /**
         * @param path the file scanned
         * @param uri  its content address, or null when it has none
         */
        void onScanCompleted(String path, Uri uri);
    }

    /** Scans each of {@code paths}: tells {@code callback}, if there is one, that the file has no content address. */
    public static void scanFile(Context context, String[] paths, String[] mimeTypes, OnScanCompletedListener callback) {
        if (paths == null || callback == null) {
            return;
        }
        for (String path : paths) {
            callback.onScanCompleted(path, null);
        }
    }
}
