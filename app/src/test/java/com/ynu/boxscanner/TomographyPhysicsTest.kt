package com.ynu.boxscanner

import com.ynu.boxscanner.fingerprint.FingerprintRepository
import com.ynu.boxscanner.model.BoxConfig
import com.ynu.boxscanner.model.ShapeCategory
import com.ynu.boxscanner.physics.TomographySolver
import com.ynu.boxscanner.sensor.SyntheticSandboxGenerator
import com.ynu.boxscanner.sensor.SyntheticSandboxGenerator.SandboxPreset
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File
import kotlin.math.abs

class TomographyPhysicsTest {

    private val stdBox = BoxConfig.PRESETS.first() // 7.5 x 7.5 x 11.0 cm

    @Test
    fun testFigurineBottomHeavyTomography() {
        val steps = SyntheticSandboxGenerator.simulateThreeSteps(stdBox, SandboxPreset.FIGURINE_85G)
        val res = TomographySolver.solve(stdBox, steps)

        // Check mass accuracy (true = 85g)
        assertTrue("Expected mass near 85g, got ${res.estimatedMassG}", res.estimatedMassG in 60f..115f)

        // Check 3D dimensions accuracy (true = [4.8, 4.5, 8.6])
        assertTrue("dX=${res.objectDimCm[0]}", abs(res.objectDimCm[0] - 4.8f) < 0.9f)
        assertTrue("dY=${res.objectDimCm[1]}", abs(res.objectDimCm[1] - 4.5f) < 0.9f)
        assertTrue("dZ=${res.objectDimCm[2]}", abs(res.objectDimCm[2] - 8.6f) < 1.1f)

        // Check bottom-heavy negative Z Center-of-Mass triangulation (true CoM Z < -0.5 cm)
        assertTrue("Expected negative Z CoM for bottom-heavy figurine, got ${res.centerOfMassCm[2]}", res.centerOfMassCm[2] < -0.4f)

        // Check shape classification
        assertEquals(ShapeCategory.ASYMMETRIC_FIGURINE, res.shapeCategory)
    }

    @Test
    fun testSphereRollingAndCenteredCoM() {
        val steps = SyntheticSandboxGenerator.simulateThreeSteps(stdBox, SandboxPreset.STEEL_BALL_130G)
        val res = TomographySolver.solve(stdBox, steps)

        assertTrue("Expected heavy ball mass > 95g, got ${res.estimatedMassG}", res.estimatedMassG in 95f..170f)
        assertEquals(ShapeCategory.SPHERE, res.shapeCategory)
        assertTrue("Centered sphere CoM should be near 0, got ${res.centerOfMassCm.contentToString()}",
            abs(res.centerOfMassCm[0]) < 0.5f && abs(res.centerOfMassCm[1]) < 0.5f && abs(res.centerOfMassCm[2]) < 0.5f
        )
    }

    @Test
    fun testCylinderAndMultiPartClassification() {
        val cylRes = TomographySolver.solve(
            stdBox,
            SyntheticSandboxGenerator.simulateThreeSteps(stdBox, SandboxPreset.CYLINDER_CAN_70G)
        )
        assertEquals(ShapeCategory.CYLINDER, cylRes.shapeCategory)

        val multiRes = TomographySolver.solve(
            stdBox,
            SyntheticSandboxGenerator.simulateThreeSteps(stdBox, SandboxPreset.MULTI_PARTS_48G)
        )
        assertEquals(ShapeCategory.MULTI_PART, multiRes.shapeCategory)
        assertTrue("Expected lighter mass ~48g, got ${multiRes.estimatedMassG}", multiRes.estimatedMassG < cylRes.estimatedMassG)
    }

    @Test
    fun testFingerprintLibraryTop1Identification() {
        val tempFile = File.createTempFile("fp_test", ".json").apply { deleteOnExit() }
        val repo = FingerprintRepository(tempFile)

        val results = SandboxPreset.entries.associateWith { preset ->
            val steps = SyntheticSandboxGenerator.simulateThreeSteps(stdBox, preset)
            val res = TomographySolver.solve(stdBox, steps)
            repo.recordOrMergeSample(preset.name, "测试盲盒弹", preset.trueMassG, res)
            res
        }

        for ((preset, queryRes) in results) {
            val matches = repo.matchTopK(queryRes, topK = 3)
            assertTrue(matches.isNotEmpty())
            assertEquals("Top-1 match should be ${preset.name}", preset.name, matches.first().entry.name)
            assertTrue("Self similarity should exceed 90%", matches.first().similarityPercent > 90f)
        }
    }
}
