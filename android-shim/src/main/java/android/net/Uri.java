package android.net;

/**
 * The type of Android's content addresses. Only its name is needed on the desktop, where nothing indexes files and so
 * no address is ever made: {@link android.media.MediaScannerConnection} reports every scanned file without one.
 */
public abstract class Uri implements Comparable<Uri> {

    private Uri() {}
}
