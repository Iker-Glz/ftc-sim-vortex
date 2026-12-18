package dev.ftcsim.acceptance;

import static org.junit.jupiter.api.Assumptions.assumeTrue;

import dev.ftcsim.importer.BuildTrust;
import dev.ftcsim.importer.ImportProgress;
import dev.ftcsim.importer.ImportRequest;
import dev.ftcsim.importer.ImportStage;
import dev.ftcsim.importer.ProjectImporter;
import dev.ftcsim.importer.pack.PackageException;
import dev.ftcsim.importer.pack.PackageLayout;
import dev.ftcsim.importer.pack.PreparedProgram;
import dev.ftcsim.simulator.RobotProgram;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.stream.Stream;

/**
 * Vortex 23481's BIOBUZZ robot project as a prepared package in a folder that survives between runs: imported from the
 * checkout the first time ({@code -Pftcsim.vortex=<checkout>}) and reused afterwards ({@code -Pftcsim.vortexPackage=<folder>}).
 * Skips cleanly when neither property is given. The project is on FTC SDK 12.0.0 with Gradle 9.1.0, so its import needs a
 * JDK 17 or 21 ({@code -Pftcsim.jdk=<JDK home>}).
 */
final class VortexFixture {

    private static final String HOW_TO_ENABLE = "Skipped: give -Pftcsim.vortexPackage=<folder> (and, the first time, "
            + "-Pftcsim.vortex=<path to the Vortex 23481 checkout> so that it is imported into it).";

    private VortexFixture() {}

    static PreparedProgram prepared() throws Exception {
        String folder = System.getProperty("ftcsim.vortexPackage");
        assumeTrue(folder != null, HOW_TO_ENABLE);
        Path packageFolder = Path.of(folder);
        String why;
        if (!Files.exists(packageFolder.resolve(PackageLayout.MANIFEST))) {
            why = "there is no package in " + packageFolder + " yet";
        } else {
            try {
                PreparedProgram cached = PreparedProgram.open(packageFolder);
                if (cached.importerRevision() >= ProjectImporter.IMPORTER_REVISION) {
                    return cached;
                }
                why = "the package in " + packageFolder + " was made by importer revision " + cached.importerRevision()
                        + " and the current one is " + ProjectImporter.IMPORTER_REVISION;
            } catch (PackageException unusable) {
                why = "the package in " + packageFolder + " cannot be used: " + unusable.getMessage();
            }
        }
        String checkout = System.getProperty("ftcsim.vortex");
        assumeTrue(checkout != null, "Skipped: " + why + "; give -Pftcsim.vortex=<path to the Vortex 23481 checkout> to import it.");
        System.out.println("VORTEX-FIXTURE> importing Vortex from " + checkout + ", because " + why);
        removeOldPackage(packageFolder);
        String sdk = System.getProperty("ftcsim.androidSdk", System.getenv("ANDROID_HOME"));
        assumeTrue(sdk != null, "No Android SDK: give -Pftcsim.androidSdk=<folder> or set ANDROID_HOME");
        Path work = packageFolder.resolveSibling(packageFolder.getFileName() + "-work");
        Files.createDirectories(work);
        ImportRequest request = ImportRequest.of(
                        Path.of(checkout),
                        work,
                        packageFolder,
                        Path.of(System.getProperty("ftcsim.jdk", System.getProperty("java.home"))),
                        Path.of(sdk),
                        BuildTrust.TRUST_BUILD_SCRIPTS)
                .withSimulatorClasspath(RobotWorld.classpath("ftcsim.simulatorClasspath"));
        List<ImportStage> stages = new ArrayList<>();
        ProjectImporter.importProject(request, new ImportProgress() {
            @Override
            public void stage(ImportStage stage) {
                stages.add(stage);
            }

            @Override
            public void message(String text) {}

            @Override
            public boolean isCancelled() {
                return false;
            }
        });
        return PreparedProgram.open(packageFolder);
    }

    private static void removeOldPackage(Path packageFolder) throws IOException {
        if (!Files.exists(packageFolder)) {
            return;
        }
        boolean isPackage = Files.exists(packageFolder.resolve(PackageLayout.MANIFEST));
        boolean unfinished;
        try (Stream<Path> children = Files.list(packageFolder)) {
            unfinished = children.allMatch(child -> List.of(PackageLayout.PROGRAM, PackageLayout.LIBRARIES, PackageLayout.RESOURCES)
                    .contains(child.getFileName().toString()));
        }
        if (!isPackage && !unfinished) {
            throw new IllegalStateException(packageFolder + " is neither a prepared package nor empty, so it is not touched: "
                    + "give -Pftcsim.vortexPackage=<another folder>");
        }
        try (Stream<Path> tree = Files.walk(packageFolder)) {
            for (Path path : tree.sorted(Comparator.reverseOrder()).toList()) {
                Files.delete(path);
            }
        }
    }

    static RobotProgram program(PreparedProgram prepared) throws IOException {
        List<Path> robot = new ArrayList<>(RobotWorld.classpath("ftcsim.simulatorClasspath"));
        robot.addAll(prepared.robotClasspath());
        return new RobotProgram(
                robot,
                prepared.applicationClasspath(),
                prepared.programClasspath(),
                prepared.manifest().project().name() + " (FTC SDK " + prepared.sdkVersion() + ")");
    }
}
