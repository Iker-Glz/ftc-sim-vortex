package android.media;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

class MediaScannerConnectionTest {

    @Test
    void everyScannedFileIsReportedWithoutAContentAddress() {
        List<String> reports = new ArrayList<>();
        MediaScannerConnection.scanFile(null, new String[] {"/sdcard/FIRST/a.txt", "/sdcard/FIRST/b"}, null,
                (path, uri) -> reports.add(path + " " + uri));
        assertEquals(List.of("/sdcard/FIRST/a.txt null", "/sdcard/FIRST/b null"), reports);
    }

    @Test
    void theSdkMayScanWithoutAListener() {
        assertDoesNotThrow(() -> MediaScannerConnection.scanFile(null, new String[] {"/sdcard/FIRST"}, null, null));
    }
}
