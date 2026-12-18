package dev.ftcsim.worker;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import dev.ftcsim.contracts.session.FieldChoice;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.Test;

class FieldRegistryTest {

    @Test
    void aBareFloorIsAlwaysThereAndNothingCanTakeItsPlaceOrAnIdTwice() {
        FieldRegistry fields = new FieldRegistry();
        fields.register("fake", () -> null);

        assertEquals(Optional.empty(), fields.create("none"));
        assertEquals(List.of("none", "fake"), fields.ids());
        assertTrue(assertThrows(IllegalArgumentException.class, () -> fields.register("none", () -> null)).getMessage().contains("taken"));
        assertTrue(assertThrows(IllegalArgumentException.class, () -> fields.register("fake", () -> null)).getMessage().contains("taken"));
    }

    @Test
    void aFieldCanBeOfferedAgainUnderAnotherIdAndNameForAnotherRobot() {
        FieldRegistry fields = WorkerMain.fields();

        assertEquals(List.of("none", "decode", "biobuzz", "vortex"), fields.ids());
        List<FieldChoice> choices = fields.choices();
        FieldChoice biobuzz = choices.stream().filter(choice -> choice.id().equals("biobuzz")).findFirst().orElseThrow();
        FieldChoice vortex = choices.stream().filter(choice -> choice.id().equals("vortex")).findFirst().orElseThrow();
        assertEquals("BIOBUZZ presented by RTX (2026-27), Vortex 23481 robot", vortex.displayName());
        assertEquals(biobuzz.startPoses(), vortex.startPoses(), "it is the same field");
        assertTrue(fields.create("vortex").isPresent());
        assertTrue(assertThrows(IllegalArgumentException.class, () -> fields.register("vortex", "again", () -> null)).getMessage().contains("taken"));
    }

    @Test
    void anUnknownIdIsAnErrorThatListsTheKnownOnes() {
        FieldRegistry fields = new FieldRegistry();
        fields.register("fake", () -> null);

        IllegalArgumentException unknown = assertThrows(IllegalArgumentException.class, () -> fields.create("decode"));

        assertEquals("there is no field 'decode'; the fields are none, fake", unknown.getMessage());
    }
}
