/**
 * Copyright (c) 2026, Elia Group (https://www.eliagroup.eu)
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/.
 * SPDX-License-Identifier: MPL-2.0
 */
package com.powsybl.openloadflow.se;

import com.powsybl.commons.PowsyblException;
import com.powsybl.commons.report.ReportNode;
import com.powsybl.ieeecdf.converter.IeeeCdfNetworkFactory;
import com.powsybl.iidm.network.Line;
import com.powsybl.iidm.network.Network;
import com.powsybl.iidm.network.ShuntCompensator;
import com.powsybl.iidm.network.ShuntCompensatorNonLinearModel;
import com.powsybl.iidm.network.TopologyKind;
import com.powsybl.iidm.network.TwoSides;
import com.powsybl.iidm.network.VoltageLevel;
import com.powsybl.loadflow.LoadFlow;
import com.powsybl.loadflow.LoadFlowParameters;
import com.powsybl.loadflow.LoadFlowResult;
import com.powsybl.math.matrix.DenseMatrix;
import com.powsybl.math.matrix.DenseMatrixFactory;
import com.powsybl.math.matrix.LUDecomposition;
import com.powsybl.math.matrix.Matrix;
import com.powsybl.math.matrix.SparseMatrix;
import com.powsybl.math.matrix.SparseMatrixFactory;
import com.powsybl.openloadflow.OpenLoadFlowProvider;
import com.powsybl.openloadflow.ac.equations.AcEquationType;
import com.powsybl.openloadflow.ac.equations.AcVariableType;
import com.powsybl.openloadflow.dc.DcValueVoltageInitializer;
import com.powsybl.openloadflow.dc.equations.DcApproximationType;
import com.powsybl.openloadflow.equations.JacobianMatrix;
import com.powsybl.openloadflow.network.FirstSlackBusSelector;
import com.powsybl.openloadflow.network.LfBranch;
import com.powsybl.openloadflow.network.LfBus;
import com.powsybl.openloadflow.network.LfDcBus;
import com.powsybl.openloadflow.network.LfNetwork;
import com.powsybl.openloadflow.network.LfNetworkParameters;
import com.powsybl.openloadflow.network.impl.Networks;
import com.powsybl.openloadflow.network.util.PreviousValueVoltageInitializer;
import com.powsybl.openloadflow.network.util.UniformValueVoltageInitializer;
import com.powsybl.openloadflow.network.util.VoltageInitializer;
import com.powsybl.openloadflow.se.solver.GainFactorization;
import com.powsybl.openloadflow.se.solver.LuGainFactorization;
import com.powsybl.openloadflow.se.solver.WlsParameters;
import com.powsybl.openloadflow.se.solver.WlsProblem;
import com.powsybl.openloadflow.se.solver.WlsSolver;
import com.powsybl.openloadflow.se.solver.WlsSolverFactory;
import com.powsybl.openloadflow.se.solver.WlsSolverResult;
import com.powsybl.openloadflow.se.solver.WlsSolverStatus;
import com.powsybl.openloadflow.test.networks.ShuntNetworkFactory;
import com.powsybl.openloadflow.util.PerUnit;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.Random;
import java.util.function.Predicate;
import java.util.stream.IntStream;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * A converged load flow gives a state whose answer is known independently. Meters
 * reading it without error must lead the estimator back to it from a flat start: the
 * least-squares optimum of a consistent, noise-free measurement set is the state that
 * produced it.
 *
 * @author Šime Pavlić {@literal <sime.pavlic at kickstage.com>}
 */
class WlsStateEstimatorTest {

    private LfNetwork lfNetwork;

    private double[] trueV;

    private double[] trueAngle;

    @BeforeEach
    void setUp() {
        solveAndLoad(IeeeCdfNetworkFactory.create14());
    }

    /** Makes the load-flow state of this network the one the meter sets of this class read. */
    private void solveAndLoad(Network network) {
        LoadFlow.Runner runner = new LoadFlow.Runner(new OpenLoadFlowProvider(new DenseMatrixFactory()));
        LoadFlowResult result = runner.run(network, new LoadFlowParameters());
        assertTrue(result.isFullyConverged(), "the reference load flow must converge");

        lfNetwork = Networks.load(network, new FirstSlackBusSelector()).get(0);
        int busCount = lfNetwork.getBuses().size();
        trueV = new double[busCount];
        trueAngle = new double[busCount];
        for (LfBus bus : lfNetwork.getBuses()) {
            trueV[bus.getNum()] = bus.getV();
            trueAngle[bus.getNum()] = bus.getAngle();
        }
    }

    @Test
    void recoversTheLoadFlowStateFromAFlatStart() {
        List<LfMeasurement> measurements = withNoiseFreeValues(describeRedundantMeterSet());

        WlsStateEstimator estimator = new WlsStateEstimator(lfNetwork, measurements);
        estimator.init(new UniformValueVoltageInitializer());
        WlsResult result = estimator.estimate();

        assertTrue(result.isConverged(), "the estimate must converge from a flat start");
        assertTrue(result.getIterationCount() <= 6,
                "expected a handful of iterations, got " + result.getIterationCount());

        // the result is in IIDM units and keyed by identifier, so compare through the network
        for (LfBus b : lfNetwork.getBuses()) {
            WlsResult.BusResult busResult = busResult(result, b.getId());
            assertEquals(trueV[b.getNum()] * b.getNominalV(), busResult.v(), 1e-6,
                    "voltage magnitude at " + b.getId());
            assertEquals(Math.toDegrees(trueAngle[b.getNum()]), busResult.angle(), 1e-6,
                    "voltage angle at " + b.getId());
            assertEquals(b.getVoltageLevelId(), busResult.voltageLevelId());
        }
    }

    @Test
    void derivesTheBranchFlowsTheEstimatedStateImplies() {
        List<LfMeasurement> measurements = withNoiseFreeValues(describeRedundantMeterSet());

        WlsStateEstimator estimator = new WlsStateEstimator(lfNetwork, measurements);
        estimator.init(new UniformValueVoltageInitializer());
        WlsResult result = estimator.estimate();

        long connectedBranches = lfNetwork.getBranches().stream()
                .filter(b -> b.getBus1() != null && b.getBus2() != null)
                .count();
        assertEquals(connectedBranches, result.getBranchResults().size(),
                "one flow per branch connected at both ends");

        for (WlsResult.BranchResult branchResult : result.getBranchResults()) {
            assertTrue(Double.isFinite(branchResult.p1()) && Double.isFinite(branchResult.p2()));
            assertTrue(branchResult.p1() + branchResult.p2() >= -1e-9,
                    "active losses cannot be negative on branch " + branchResult.branchId());
        }
    }

    @Test
    void reportsTheAngleReferenceAndTheObjectiveItMinimized() {
        List<LfMeasurement> measurements = withNoiseFreeValues(describeRedundantMeterSet());

        WlsStateEstimator estimator = new WlsStateEstimator(lfNetwork, measurements);
        estimator.init(new UniformValueVoltageInitializer());
        WlsResult result = estimator.estimate();

        assertEquals(WlsResult.Status.ESTIMATED, result.getStatus());
        assertEquals(lfNetwork.getBuses().stream().filter(LfBus::isReference).count(),
                result.getReferenceBusIds().size(),
                "every pinned angle must be reported, one per synchronous component");
        assertTrue(result.getReferenceBusIds().stream()
                .allMatch(id -> lfNetwork.getBusById(id).isReference()));
        assertEquals(0.0, result.getObjectiveFunctionValue(), 1e-12,
                "noise-free measurements leave no residual to minimize");
        assertTrue(result.getStatusText().isEmpty(), "an estimate that worked has nothing to explain");
    }

    private static WlsResult.BusResult busResult(WlsResult result, String busId) {
        return result.getBusResults().stream()
                .filter(b -> b.busId().equals(busId))
                .findFirst()
                .orElseThrow();
    }

    @Test
    void leavesTheStateUntouchedWhenStartedAtTheAnswer() {
        List<LfMeasurement> measurements = withNoiseFreeValues(describeRedundantMeterSet());

        WlsStateEstimator estimator = new WlsStateEstimator(lfNetwork, measurements);
        estimator.init(new PreviousValueVoltageInitializer());
        WlsResult result = estimator.estimate();

        assertTrue(result.isConverged());
        assertEquals(1, result.getIterationCount(), "a converged start needs a single confirming iteration");
    }

    @Test
    void weighsAPreciseMeterMoreThanACrudeOne() {
        LfBus bus = lfNetwork.getBuses().get(1);
        // two readings of the same voltage disagreeing by 0.1 pu, the second ten times
        // more precise: the estimate must land near the second
        List<LfMeasurement> measurements = new ArrayList<>(withNoiseFreeValues(describeRedundantMeterSet()));
        measurements.add(LfMeasurement.of(AcEquationType.BUS_TARGET_V, bus, trueV[bus.getNum()] - 0.05, 0.1));
        measurements.add(LfMeasurement.of(AcEquationType.BUS_TARGET_V, bus, trueV[bus.getNum()] + 0.05, 0.01));

        WlsStateEstimator estimator = new WlsStateEstimator(lfNetwork, measurements);
        estimator.init(new UniformValueVoltageInitializer());
        WlsResult result = estimator.estimate();

        assertTrue(result.isConverged());
        assertTrue(busResult(result, bus.getId()).v() > trueV[bus.getNum()] * bus.getNominalV(),
                "the estimate must be pulled towards the more precise of the two readings");
    }

    @Test
    void refusesAReadingOfSomethingNoMeterReads() {
        LfBus bus = lfNetwork.getBuses().get(0);
        LfBranch branch = lfNetwork.getBranches().get(0);

        assertThrows(IllegalArgumentException.class,
                () -> LfMeasurement.of(AcEquationType.BUS_TARGET_PHI, bus, 0, 0.01));
        assertThrows(IllegalArgumentException.class,
                () -> LfMeasurement.of(AcEquationType.BRANCH_TARGET_P1, bus, 0, 0.01));
        assertThrows(IllegalArgumentException.class,
                () -> LfMeasurement.of(AcEquationType.BUS_TARGET_V, branch, 0, 0.01));
    }

    @Test
    void refusesAReadingThatIsNotAFiniteNumber() {
        LfBus bus = lfNetwork.getBuses().get(0);

        assertThrows(IllegalArgumentException.class,
                () -> LfMeasurement.of(AcEquationType.BUS_TARGET_V, bus, Double.NaN, 0.01));
        assertThrows(IllegalArgumentException.class,
                () -> LfMeasurement.of(AcEquationType.BUS_TARGET_V, bus, Double.POSITIVE_INFINITY, 0.01));
    }

    @Test
    void countsBothShuntContributionsInABusInjection() {
        Network network = ShuntNetworkFactory.create();
        ShuntCompensator shunt = network.getShuntCompensator("SHUNT");
        shunt.setSectionCount(1);
        // a lossy shunt, so the active contribution G*V^2 is separable from zero
        ((ShuntCompensatorNonLinearModel) shunt.getModel()).getAllSections().getFirst().setG(1e-5);

        LoadFlow.Runner runner = new LoadFlow.Runner(new OpenLoadFlowProvider(new DenseMatrixFactory()));
        assertTrue(runner.run(network, new LoadFlowParameters()).isFullyConverged());

        LfNetwork lf = Networks.load(network, new FirstSlackBusSelector()).get(0);
        LfBus shuntBus = lf.getBuses().stream()
                .filter(b -> b.getShunt().isPresent() || b.getControllerShunt().isPresent() || b.getSvcShunt().isPresent())
                .findFirst()
                .orElseThrow();

        // the bus carries a shunt and a line and nothing else, so its device injection is
        // zero: the line flow and the shunt must cancel on both axes
        List<LfMeasurement> injections = List.of(
                LfMeasurement.of(AcEquationType.BUS_TARGET_P, shuntBus, 0, 0.01),
                LfMeasurement.of(AcEquationType.BUS_TARGET_Q, shuntBus, 0, 0.01));
        WlsStateEstimator probe = new WlsStateEstimator(lf, injections);
        probe.init(new PreviousValueVoltageInitializer());
        double[] predicted = probe.evaluate();

        assertEquals(0, predicted[0], 1e-9, "active injection at a bus carrying only a shunt and a line");
        assertEquals(0, predicted[1], 1e-9, "reactive injection at the same bus");
    }

    /**
     * Voltage at every bus, injections everywhere, and flows on both sides of every
     * branch: comfortably more readings than the 2n - 1 unknowns.
     */
    private List<LfMeasurement> describeRedundantMeterSet() {
        List<LfMeasurement> measurements = new ArrayList<>();
        for (LfBus bus : lfNetwork.getBuses()) {
            measurements.add(LfMeasurement.of(AcEquationType.BUS_TARGET_V, bus, 0, 0.004));
            measurements.add(LfMeasurement.of(AcEquationType.BUS_TARGET_P, bus, 0, 0.01));
            measurements.add(LfMeasurement.of(AcEquationType.BUS_TARGET_Q, bus, 0, 0.01));
        }
        for (LfBranch branch : lfNetwork.getBranches()) {
            if (branch.getBus1() == null || branch.getBus2() == null) {
                continue;
            }
            for (TwoSides side : TwoSides.values()) {
                measurements.add(LfMeasurement.of(AcEquationType.branchTargetP(side), branch, 0, 0.01));
                measurements.add(LfMeasurement.of(AcEquationType.branchTargetQ(side), branch, 0, 0.01));
            }
        }
        return measurements;
    }

    /**
     * Replaces the placeholder values of a meter set with what those meters would read
     * in the load-flow state, so the readings carry no error.
     */
    private List<LfMeasurement> withNoiseFreeValues(List<LfMeasurement> described) {
        WlsStateEstimator probe = new WlsStateEstimator(lfNetwork, described);
        probe.init(new PreviousValueVoltageInitializer());
        double[] exact = probe.evaluate();

        List<LfMeasurement> measurements = new ArrayList<>(described.size());
        for (int i = 0; i < described.size(); i++) {
            LfMeasurement m = described.get(i);
            measurements.add(new LfMeasurement(m.type(), m.element(), exact[i], m.sigmaPu(),
                    m.sourceMeasurementIds()));
        }
        return measurements;
    }

    @Test
    void reportsOneResidualPerReadingInTheUnitsIidmUses() {
        List<LfMeasurement> measurements = withNoiseFreeValues(describeRedundantMeterSet());

        WlsResult result = estimateFromFlat(measurements);

        assertEquals(measurements.size(), result.getMeasurementResults().size(),
                "every reading must be reported on, whether or not it stood out");
        for (int i = 0; i < measurements.size(); i++) {
            LfMeasurement measurement = measurements.get(i);
            WlsResult.MeasurementResult reported = result.getMeasurementResults().get(i);
            assertEquals(measurement.type(), reported.type(), "reading " + i);
            double unit = measurement.type() == AcEquationType.BUS_TARGET_V
                    ? ((LfBus) measurement.element()).getNominalV()
                    : PerUnit.SB;
            assertEquals(measurement.valuePu() * unit, reported.value(), 1e-9,
                    "the reading must come back in the unit IIDM uses");
            assertEquals(0, reported.residual(), 1e-6,
                    "noise-free readings leave nothing for the estimate to disagree with");
        }
    }

    @Test
    void countsTheReadingsInExcessOfTheUnknowns() {
        List<LfMeasurement> measurements = withNoiseFreeValues(describeRedundantMeterSet());

        WlsResult result = estimateFromFlat(measurements);

        long references = lfNetwork.getBuses().stream().filter(LfBus::isReference).count();
        int unknowns = 2 * lfNetwork.getBuses().size() - (int) references;
        assertEquals(measurements.size() - unknowns, result.getDegreesOfFreedom());
    }

    @Test
    void addsTheWeightedResidualsUpIntoTheObjectiveFunction() {
        List<LfMeasurement> measurements = moveOneReading(
                withNoiseFreeValues(describeRedundantMeterSet()), 1, 20);

        WlsResult result = estimateFromFlat(measurements);

        double sum = result.getMeasurementResults().stream()
                .mapToDouble(WlsResult.MeasurementResult::weightedSquaredResidual)
                .sum();
        assertTrue(sum > 0, "a reading moved off the true state must leave a residual behind");
        assertEquals(sum, result.getObjectiveFunctionValue(), 1e-6 * sum,
                "the objective function is what a chi-square test reads, so it must be the sum of"
                        + " exactly the residuals reported");
    }

    @Test
    void makesABadReadingStandOutInTheNormalizedResiduals() {
        int corrupted = 1; // the active injection at the first bus
        List<LfMeasurement> clean = withNoiseFreeValues(describeRedundantMeterSet());
        assertEquals(AcEquationType.BUS_TARGET_P, clean.get(corrupted).type());
        List<LfMeasurement> measurements = moveOneReading(clean, corrupted, 20);

        WlsResult result = estimateFromFlat(measurements);

        List<WlsResult.MeasurementResult> reported = result.getMeasurementResults();
        int worst = 0;
        for (int i = 1; i < reported.size(); i++) {
            if (Math.abs(reported.get(i).normalizedResidual())
                    > Math.abs(reported.get(worst).normalizedResidual())) {
                worst = i;
            }
        }
        assertEquals(corrupted, worst, "the reading that was moved must be the one that stands out");
        assertTrue(Math.abs(reported.get(worst).normalizedResidual()) > 3,
                "a reading 20 standard deviations off must clear any sane detection threshold, was "
                        + reported.get(worst).normalizedResidual());
    }

    @Test
    void keepsEveryRedundancyBetweenNothingAndTheWholeReading() {
        List<LfMeasurement> measurements = withNoiseFreeValues(describeRedundantMeterSet());

        WlsResult result = estimateFromFlat(measurements);

        for (WlsResult.MeasurementResult reported : result.getMeasurementResults()) {
            assertTrue(reported.redundancy() >= 0 && reported.redundancy() <= 1 + 1e-9,
                    "a residual cannot keep more variance than its reading had: "
                            + reported.redundancy() + " on " + reported.elementId());
        }
    }

    @Test
    void leavesNoTestableResidualWhenEveryReadingIsCritical() {
        List<LfMeasurement> measurements = withNoiseFreeValues(describeMinimalMeterSet());

        WlsResult result = estimateFromFlat(measurements);

        assertEquals(WlsResult.Status.ESTIMATED, result.getStatus());
        assertEquals(0, result.getDegreesOfFreedom(), "a minimal meter set has no reading to spare");
        for (WlsResult.MeasurementResult reported : result.getMeasurementResults()) {
            assertTrue(reported.isCritical(),
                    "removing any of these readings loses observability: " + reported.elementId());
            assertEquals(0, reported.redundancy());
            assertTrue(Double.isNaN(reported.normalizedResidual()),
                    "the estimate reproduces a critical reading whatever it says, so there is no"
                            + " residual of it to test");
        }
    }

    @Test
    void solvesSparselyUnlessAskedForDenseMatrices() {
        List<LfMeasurement> measurements = withNoiseFreeValues(describeRedundantMeterSet());

        WlsStateEstimator sparse = new WlsStateEstimator(lfNetwork, measurements);
        sparse.init(new UniformValueVoltageInitializer());
        WlsResult sparseResult = sparse.estimate();

        WlsStateEstimator dense = new WlsStateEstimator(lfNetwork, measurements, new DenseMatrixFactory());
        dense.init(new UniformValueVoltageInitializer());
        WlsResult denseResult = dense.estimate();

        assertInstanceOf(SparseMatrix.class, sparse.getGainMatrix(),
                "the gain matrix must come from the factory the estimator was given");
        assertInstanceOf(DenseMatrix.class, dense.getGainMatrix());
        assertEquals(sparseResult.getIterationCount(), denseResult.getIterationCount(),
                "the two differ in storage, not in arithmetic");
        for (int i = 0; i < sparseResult.getBusResults().size(); i++) {
            WlsResult.BusResult fromSparse = sparseResult.getBusResults().get(i);
            WlsResult.BusResult fromDense = denseResult.getBusResults().get(i);
            assertEquals(fromDense.v(), fromSparse.v(), 1e-9, fromSparse.busId());
            assertEquals(fromDense.angle(), fromSparse.angle(), 1e-9, fromSparse.busId());
            assertEquals(fromDense.vStandardDeviation(), fromSparse.vStandardDeviation(), 1e-9,
                    fromSparse.busId());
        }
    }

    @Test
    void reportsBusAccuraciesThatMatchTheInverseOfTheGainMatrix() {
        WlsStateEstimator estimator = new WlsStateEstimator(lfNetwork,
                withNoiseFreeValues(describeRedundantMeterSet()));
        estimator.init(new UniformValueVoltageInitializer());
        WlsResult result = estimator.estimate();

        // invert the gain matrix the long way round, as a check on accuracies the estimator derives
        // one unknown at a time without ever forming the inverse
        DenseMatrix gain = estimator.getGainMatrix().toDense();
        DenseMatrix inverse = new DenseMatrix(gain.getRowCount(), gain.getColumnCount());
        for (int i = 0; i < gain.getRowCount(); i++) {
            inverse.set(i, i, 1);
        }
        try (LUDecomposition lu = gain.decomposeLU()) {
            lu.solve(inverse);
        }
        double[] expected = new double[gain.getRowCount()];
        for (int i = 0; i < expected.length; i++) {
            expected[i] = inverse.get(i, i);
        }
        Arrays.sort(expected);

        List<Double> reported = new ArrayList<>();
        for (WlsResult.BusResult busResult : result.getBusResults()) {
            double nominalV = lfNetwork.getBusById(busResult.busId()).getNominalV();
            reported.add(Math.pow(busResult.vStandardDeviation() / nominalV, 2));
            if (!Double.isNaN(busResult.angleStandardDeviation())) {
                reported.add(Math.pow(Math.toRadians(busResult.angleStandardDeviation()), 2));
            }
        }
        double[] actual = reported.stream().mapToDouble(Double::doubleValue).sorted().toArray();

        assertEquals(expected.length, actual.length,
                "every unknown must get an accuracy and nothing else may");
        for (int i = 0; i < expected.length; i++) {
            assertEquals(expected[i], actual[i], 1e-12 + 1e-6 * Math.abs(expected[i]), "variance " + i);
        }
    }

    @Test
    void reportsHowTightlyTheMetersPinEachBusDown() {
        List<LfMeasurement> measurements = withNoiseFreeValues(describeRedundantMeterSet());

        WlsResult result = estimateFromFlat(measurements);

        for (WlsResult.BusResult busResult : result.getBusResults()) {
            assertTrue(busResult.vStandardDeviation() > 0 && busResult.vStandardDeviation() < 1,
                    "a metered bus voltage must come with a usable accuracy, was "
                            + busResult.vStandardDeviation() + " kV at " + busResult.busId());
            boolean reference = result.getReferenceBusIds().contains(busResult.busId());
            assertEquals(reference, Double.isNaN(busResult.angleStandardDeviation()),
                    "a pinned angle is not estimated, so it has no accuracy: " + busResult.busId());
        }
    }

    private WlsResult estimateFromFlat(List<LfMeasurement> measurements) {
        WlsStateEstimator estimator = new WlsStateEstimator(lfNetwork, measurements);
        estimator.init(new UniformValueVoltageInitializer());
        return estimator.estimate();
    }

    /** Moves one reading off the true state by a multiple of its own standard deviation. */
    private static List<LfMeasurement> moveOneReading(List<LfMeasurement> measurements, int index,
                                                      double standardDeviations) {
        List<LfMeasurement> moved = new ArrayList<>(measurements);
        LfMeasurement m = moved.get(index);
        moved.set(index, new LfMeasurement(m.type(), m.element(),
                m.valuePu() + standardDeviations * m.sigmaPu(), m.sigmaPu(), m.sourceMeasurementIds()));
        return moved;
    }

    /**
     * Voltage at every bus and one active flow per branch of a spanning tree: 2n - 1 readings for
     * 2n - 1 unknowns, which determines the state and leaves nothing over to check it with.
     */
    private List<LfMeasurement> describeMinimalMeterSet() {
        List<LfMeasurement> measurements = new ArrayList<>();
        for (LfBus bus : lfNetwork.getBuses()) {
            measurements.add(LfMeasurement.of(AcEquationType.BUS_TARGET_V, bus, 0, 0.004));
        }
        int[] component = new int[lfNetwork.getBuses().size()];
        for (int i = 0; i < component.length; i++) {
            component[i] = i;
        }
        for (LfBranch branch : lfNetwork.getBranches()) {
            if (branch.getBus1() == null || branch.getBus2() == null) {
                continue;
            }
            int end1 = rootOf(component, branch.getBus1().getNum());
            int end2 = rootOf(component, branch.getBus2().getNum());
            if (end1 == end2) {
                continue; // the branch closes a loop, and a loop flow adds no new angle
            }
            component[end1] = end2;
            measurements.add(LfMeasurement.of(AcEquationType.branchTargetP(TwoSides.ONE), branch, 0, 0.01));
        }
        return measurements;
    }

    private static int rootOf(int[] component, int bus) {
        int root = bus;
        while (component[root] != root) {
            root = component[root];
        }
        return root;
    }

    @Test
    void estimatesFromCurrentReadingsAlongsidePowerOnes() {
        List<LfMeasurement> measurements = withNoiseFreeValues(withCurrentReadings(describeRedundantMeterSet()));

        WlsStateEstimator estimator = new WlsStateEstimator(lfNetwork, measurements);
        estimator.init(new PreviousValueVoltageInitializer());
        WlsResult result = estimator.estimate();

        assertEquals(WlsResult.Status.ESTIMATED, result.getStatus());
        List<WlsResult.MeasurementResult> currents = result.getMeasurementResults().stream()
                .filter(m -> m.type() == AcEquationType.BRANCH_TARGET_I1 || m.type() == AcEquationType.BRANCH_TARGET_I2)
                .toList();
        assertFalse(currents.isEmpty(), "a current reading must reach the solver, not be refused by it");
        for (WlsResult.MeasurementResult current : currents) {
            assertEquals(0, current.residual(), 1e-6,
                    "a noise-free current reading leaves no residual on " + current.elementId());
            assertTrue(current.value() > 0, "a current comes back in amperes, so it is positive");
        }
    }

    @Test
    void leavesCurrentReadingsOutOfTheFirstIterationFromAFlatStart() {
        List<LfMeasurement> measurements = withNoiseFreeValues(withCurrentReadings(describeRedundantMeterSet()));

        WlsResult result = estimateFromFlat(measurements);

        assertEquals(WlsResult.Status.ESTIMATED, result.getStatus(), result.getStatusText());
        for (LfBus bus : lfNetwork.getBuses()) {
            assertEquals(trueV[bus.getNum()] * bus.getNominalV(), busResult(result, bus.getId()).v(), 1e-6);
        }
    }

    @Test
    void aCurrentReadingHasNoDerivativeAtAFlatStart() {
        List<LfMeasurement> measurements = withNoiseFreeValues(withCurrentReadings(describeRedundantMeterSet()));
        WlsStateEstimator estimator = new WlsStateEstimator(lfNetwork, measurements);

        WlsResult result = estimator.estimate(new WlsParameters(WlsParameters.DEFAULT_MAX_ITERATIONS,
                WlsParameters.DEFAULT_TOLERANCE, WlsParameters.DEFAULT_MAX_STEP, false));

        assertEquals(WlsResult.Status.FAILED, result.getStatus(),
                "which is why the first iteration leaves current readings out unless told otherwise");
        assertTrue(result.getStatusText().contains("derivative"), result.getStatusText());
    }

    private List<LfMeasurement> withCurrentReadings(List<LfMeasurement> described) {
        List<LfMeasurement> withCurrents = new ArrayList<>(described);
        for (LfBranch branch : lfNetwork.getBranches()) {
            if (branch.getBus1() != null && branch.getBus2() != null) {
                for (TwoSides side : TwoSides.values()) {
                    withCurrents.add(LfMeasurement.of(AcEquationType.branchTargetI(side), branch, 0, 0.05));
                }
            }
        }
        return withCurrents;
    }

    @Test
    void scalesAStepLongerThanTheLimitDownToIt() {
        WlsStateEstimator estimator = new WlsStateEstimator(lfNetwork,
                withNoiseFreeValues(describeRedundantMeterSet()));

        // from a flat start the first whole step moves some angle by more than 0.05 rad
        WlsResult result = estimator.estimate(new WlsParameters(1, WlsParameters.DEFAULT_TOLERANCE, 0.05, true));

        double largestChange = 0;
        for (LfBus bus : lfNetwork.getBuses()) {
            WlsResult.BusResult busResult = busResult(result, bus.getId());
            largestChange = Math.max(largestChange, Math.abs(busResult.v() / bus.getNominalV() - 1));
            largestChange = Math.max(largestChange, Math.abs(Math.toRadians(busResult.angle())));
        }
        assertEquals(0.05, largestChange, 1e-12, "the largest change is brought to the limit and the rest keep their proportion");
    }

    @Test
    void iteratesWithTheSolverItIsGiven() {
        // a solver that calls the start the answer, which no other could be mistaken for
        WlsSolverFactory standingStill = new WlsSolverFactory() {
            @Override
            public String getName() {
                return "STANDING_STILL";
            }

            @Override
            public WlsSolver create(WlsProblem problem, JacobianMatrix<AcVariableType, AcEquationType> jacobian,
                                    WlsParameters parameters) {
                return new WlsSolver() {
                    @Override
                    public String getName() {
                        return "STANDING_STILL";
                    }

                    @Override
                    public WlsSolverResult run() {
                        return new WlsSolverResult(WlsSolverStatus.CONVERGED, "", 0);
                    }

                    @Override
                    public GainFactorization factorizeGain(Matrix scaledJacobian) {
                        return new LuGainFactorization(scaledJacobian);
                    }
                };
            }
        };
        WlsStateEstimator estimator = new WlsStateEstimator(lfNetwork,
                withNoiseFreeValues(describeRedundantMeterSet()), new SparseMatrixFactory(), standingStill);

        WlsResult result = estimator.estimate();

        assertEquals(WlsResult.Status.ESTIMATED, result.getStatus());
        assertEquals(0, result.getIterationCount());
        LfBus bus = lfNetwork.getBuses().get(1);
        assertEquals(bus.getNominalV(), busResult(result, bus.getId()).v(), 1e-9, "still at the flat start");
        assertTrue(busResult(result, bus.getId()).vStandardDeviation() > 0,
                "the accuracy is worked out with the factorization the solver supplies");
    }

    @Test
    void callsAMeasurementSetThatDeterminesNothingUnobservable() {
        LfBranch branch = branchAtTheReferenceBus();
        // one flow reading against three unknowns: a voltage at either end and the angle at the far one
        List<LfMeasurement> measurements = List.of(
                LfMeasurement.of(AcEquationType.branchTargetP(TwoSides.ONE), branch, 0.1, 0.01));

        WlsResult result = estimateFromFlat(measurements);

        assertEquals(WlsResult.Status.UNOBSERVABLE, result.getStatus());
        assertTrue(result.getStatusText().contains("0 of 14 buses"), result.getStatusText());
        assertEquals(0, result.getIterationCount(), "where the readings are already says so, and nothing is solved");
        assertTrue(result.getBusResults().isEmpty(), "no bus carries an estimate");
        assertTrue(result.getMeasurementResults().isEmpty(), "and no reading took part in one");
        assertFalse(result.getObservability().isRelevant(0));
    }

    private LfBranch branchAtTheReferenceBus() {
        return lfNetwork.getBranches().stream()
                .filter(b -> b.getBus1() != null && b.getBus2() != null)
                .filter(b -> b.getBus1().isReference() || b.getBus2().isReference())
                .findFirst()
                .orElseThrow();
    }

    @Test
    void estimatesAnIslandThatDoesNotHoldTheReferenceBus() {
        LfBranch branch = lfNetwork.getBranches().stream()
                .filter(b -> b.getBus1() != null && b.getBus2() != null)
                .filter(b -> !b.getBus1().isReference() && !b.getBus2().isReference())
                .findFirst()
                .orElseThrow();
        // enough to settle both voltages and the angle between them, away from the network's reference bus
        List<LfMeasurement> measurements = withNoiseFreeValues(List.of(
                LfMeasurement.of(AcEquationType.BUS_TARGET_V, branch.getBus1(), 0, 0.004),
                LfMeasurement.of(AcEquationType.BUS_TARGET_V, branch.getBus2(), 0, 0.004),
                LfMeasurement.of(AcEquationType.BRANCH_TARGET_P1, branch, 0, 0.01),
                LfMeasurement.of(AcEquationType.BRANCH_TARGET_Q1, branch, 0, 0.01)));

        WlsResult result = estimateFromFlat(measurements);

        assertEquals(WlsResult.Status.ESTIMATED, result.getStatus(), result.getStatusText());
        assertEquals(2, result.getBusResults().size(), "the two buses the readings determine, and no other");
        assertEquals(1, result.getReferenceBusIds().size(), "the island counts its angles from a bus of its own");
        LfBus first = branch.getBus1().getNum() < branch.getBus2().getNum() ? branch.getBus1() : branch.getBus2();
        assertEquals(first.getId(), result.getReferenceBusIds().get(0));
        double angle1 = busResult(result, branch.getBus1().getId()).angle();
        double angle2 = busResult(result, branch.getBus2().getId()).angle();
        assertEquals(Math.toDegrees(trueAngle[branch.getBus1().getNum()] - trueAngle[branch.getBus2().getNum()]), angle1 - angle2, 1e-6);
        assertEquals(trueV[branch.getBus1().getNum()] * branch.getBus1().getNominalV(), busResult(result, branch.getBus1().getId()).v(), 1e-6);
        assertEquals(List.of(branch.getId()), result.getBranchResults().stream().map(WlsResult.BranchResult::branchId).toList());
    }

    @Test
    void callsAnEmptyMeasurementSetUnobservable() {
        WlsResult result = estimateFromFlat(List.of());

        assertEquals(WlsResult.Status.UNOBSERVABLE, result.getStatus());
        assertTrue(result.getBusResults().isEmpty(), "no reading, no estimate");
    }

    /** Every reading of the redundant set but those this predicate picks. */
    private List<LfMeasurement> redundantSetWithout(Predicate<LfMeasurement> dropped) {
        return describeRedundantMeterSet().stream().filter(dropped.negate()).toList();
    }

    private static boolean isAt(LfMeasurement measurement, LfBus bus) {
        return measurement.element() == bus;
    }

    private static boolean isInjection(LfMeasurement measurement) {
        return measurement.type() == AcEquationType.BUS_TARGET_P || measurement.type() == AcEquationType.BUS_TARGET_Q;
    }

    @Test
    void findsTheWholeNetworkObservableUnderARedundantMeterSet() {
        List<LfMeasurement> measurements = describeRedundantMeterSet();

        LfObservability observability = ObservabilityAnalysis.analyse(lfNetwork, measurements, true);

        assertTrue(observability.isFullyObservable());
        assertEquals(1, observability.getIslands().size());
        LfObservability.Island island = observability.getIslands().get(0);
        assertEquals(LfObservability.IslandStatus.OBSERVABLE, island.status());
        assertEquals(lfNetwork.getBuses().size(), island.busIds().size());
        assertTrue(lfNetwork.getBusById(island.referenceBusId()).isReference(), "the island holds the network's reference bus and uses it");
        assertTrue(observability.getUnobservableBranchIds().isEmpty());
        for (int i = 0; i < measurements.size(); i++) {
            assertTrue(observability.isRelevant(i));
            assertEquals(Optional.of(true), observability.isRedundant(i), "every quantity of this set is read more than one way");
        }
    }

    @Test
    void callsCriticalTheReadingsTheEstimateLaterFindsCritical() {
        List<LfMeasurement> measurements = withNoiseFreeValues(describeMinimalMeterSet());

        WlsResult result = estimateFromFlat(measurements);

        assertEquals(WlsResult.Status.ESTIMATED, result.getStatus(), result.getStatusText());
        LfObservability observability = ObservabilityAnalysis.analyse(lfNetwork, measurements, true);
        for (int i = 0; i < measurements.size(); i++) {
            assertEquals(Optional.of(false), observability.isRedundant(i),
                    "the placement alone says what the gain matrix confirms: " + measurements.get(i).element().getId());
            assertTrue(result.getMeasurementResults().get(i).isCritical());
        }
        assertTrue(result.getObservability().isRedundant(0).isEmpty(), "an estimate does not need the critical readings and leaves that search out");
    }

    @Test
    void reachesABusWithoutAMeterThroughTheInjectionOfItsNeighbor() {
        LfBranch stub = lfNetwork.getBranchById("L7-8-1");
        LfBus end = stub.getBus2();
        List<LfMeasurement> measurements = redundantSetWithout(m -> isAt(m, end) || m.element() == stub);

        LfObservability observability = ObservabilityAnalysis.analyse(lfNetwork, measurements);

        assertTrue(observability.isFullyObservable(),
                "the injection at the near end less the flows read on its other branches is the flow to the far end");
    }

    @Test
    void estimatesTheRestWhereAStubHasNoReadingToReachIt() {
        LfBranch stub = lfNetwork.getBranchById("L7-8-1");
        LfBus near = stub.getBus1();
        LfBus end = stub.getBus2();
        List<LfMeasurement> measurements = withNoiseFreeValues(
                redundantSetWithout(m -> isAt(m, end) || m.element() == stub || isAt(m, near) && isInjection(m)));

        WlsStateEstimator estimator = new WlsStateEstimator(lfNetwork, measurements);
        WlsResult result = estimator.estimate();

        LfObservability observability = result.getObservability();
        assertFalse(observability.isFullyObservable());
        assertEquals(List.of(stub.getId()), observability.getUnobservableBranchIds());
        assertEquals(LfObservability.IslandStatus.NON_OBSERVABLE, observability.getIsland(end.getId()).orElseThrow().status());
        assertEquals(List.of(end.getId()), observability.getIsland(end.getId()).orElseThrow().busIds());
        assertEquals(13, observability.getIsland(near.getId()).orElseThrow().busIds().size());

        assertEquals(WlsResult.Status.ESTIMATED, result.getStatus(), result.getStatusText());
        assertEquals(13, result.getBusResults().size());
        assertTrue(result.getBusResults().stream().noneMatch(bus -> bus.busId().equals(end.getId())), "the stub end carries no estimate");
        assertTrue(result.getBranchResults().stream().noneMatch(branch -> branch.branchId().equals(stub.getId())));
        for (WlsResult.BusResult bus : result.getBusResults()) {
            LfBus lfBus = lfNetwork.getBusById(bus.busId());
            assertEquals(trueV[lfBus.getNum()] * lfBus.getNominalV(), bus.v(), 1e-6);
        }
        assertEquals(measurements.size() - (2 * 13 - 1), result.getDegreesOfFreedom());
    }

    @Test
    void leavesOutAnInjectionThatReachesIntoAnUnobservedPart() {
        LfBus hub = lfNetwork.getBranchById("L6-12-1").getBus1();
        LfBus first = lfNetwork.getBranchById("L6-12-1").getBus2();
        LfBus second = lfNetwork.getBranchById("L6-13-1").getBus2();
        List<LfMeasurement> measurements = withNoiseFreeValues(describeAPairWithoutReadings());

        WlsResult result = estimateFromFlat(measurements);

        LfObservability observability = ObservabilityAnalysis.analyse(lfNetwork, measurements, true);
        assertEquals(4, observability.getUnobservableBranchIds().size(), "the three branches into the pair and the one between them");
        assertEquals(List.of(first.getId(), second.getId()), observability.getIsland(first.getId()).orElseThrow().busIds(),
                "the two are reported as one stretch that is not observable");
        for (int i = 0; i < measurements.size(); i++) {
            // the injection at the hub faces two flows nobody can settle, so it says nothing about the island it sits in
            boolean atTheEdge = isAt(measurements.get(i), hub) && isInjection(measurements.get(i));
            assertEquals(!atTheEdge, observability.isRelevant(i));
            assertEquals(atTheEdge, observability.isRedundant(i).isEmpty());
        }
        assertEquals(WlsResult.Status.ESTIMATED, result.getStatus(), result.getStatusText());
        assertEquals(12, result.getBusResults().size());
        assertEquals(measurements.size() - 2, result.getMeasurementResults().size(), "the two readings left out are not reported on");
        assertEquals(IntStream.range(0, measurements.size()).filter(observability::isRelevant).boxed().toList(),
                result.getMeasurementResults().stream().map(WlsResult.MeasurementResult::readingIndex).toList(),
                "each entry names the reading it reports on");
        assertEquals(trueV[hub.getNum()] * hub.getNominalV(), busResult(result, hub.getId()).v(), 1e-6);
    }

    /** The redundant set without a reading at the two buses behind bus 6, and without an injection beyond them that would settle a flow into them. */
    private List<LfMeasurement> describeAPairWithoutReadings() {
        LfBus first = lfNetwork.getBranchById("L6-12-1").getBus2();
        LfBus second = lfNetwork.getBranchById("L6-13-1").getBus2();
        LfBus beyond = lfNetwork.getBranchById("L13-14-1").getBus2();
        Predicate<LfMeasurement> touchesThePair = m -> isAt(m, first) || isAt(m, second)
                || m.element() instanceof LfBranch branch && (first.getBranches().contains(branch) || second.getBranches().contains(branch));
        return redundantSetWithout(touchesThePair.or(m -> isAt(m, beyond) && isInjection(m)));
    }

    @Test
    void estimatesTheRestWhereAnUnobservedBusStartsWithoutAVoltage() {
        LfBus unobserved = lfNetwork.getBranchById("L6-12-1").getBus2();
        WlsStateEstimator estimator = new WlsStateEstimator(lfNetwork, withNoiseFreeValues(describeAPairWithoutReadings()));
        // what a start taken from the network gives a bus the network holds no voltage for
        VoltageInitializer flat = new UniformValueVoltageInitializer();
        estimator.init(new VoltageInitializer() {
            @Override
            public void prepare(LfNetwork network, ReportNode reportNode) {
                flat.prepare(network, reportNode);
            }

            @Override
            public double getMagnitude(LfBus bus) {
                return bus == unobserved ? Double.NaN : flat.getMagnitude(bus);
            }

            @Override
            public double getAngle(LfBus bus) {
                return flat.getAngle(bus);
            }

            @Override
            public double getDcVoltage(LfDcBus dcBus) {
                return flat.getDcVoltage(dcBus);
            }
        });

        WlsResult result = estimator.estimate();

        assertEquals(WlsResult.Status.ESTIMATED, result.getStatus(), "a reading that is left out depends on a state that may hold anything: "
                + result.getStatusText());
        assertEquals(12, result.getBusResults().size());
    }

    @Test
    void countsTheAngleOfABusThatIsAnIslandByItselfFromZero() {
        LfBus bus = lfNetwork.getBuses().get(3);
        List<LfMeasurement> measurements = withNoiseFreeValues(List.of(LfMeasurement.of(AcEquationType.BUS_TARGET_V, bus, 0, 0.004)));

        WlsResult result = estimateFromFlat(measurements);

        assertEquals(WlsResult.Status.ESTIMATED, result.getStatus(), result.getStatusText());
        assertEquals(List.of(bus.getId()), result.getReferenceBusIds());
        assertEquals(1, result.getBusResults().size());
        assertEquals(trueV[bus.getNum()] * bus.getNominalV(), result.getBusResults().get(0).v(), 1e-6);
        assertEquals(0, result.getBusResults().get(0).angle(), "no reading involves its angle, and it is its own reference");
    }

    /** The three transformers between the high and the low voltage side of the 14 bus network, and the buses at their ends. */
    private List<LfBranch> ties() {
        return List.of(lfNetwork.getBranchById("T4-7-1"), lfNetwork.getBranchById("T4-9-1"), lfNetwork.getBranchById("T5-6-1"));
    }

    private List<LfMeasurement> describeTwoIslands() {
        List<LfBranch> ties = ties();
        return redundantSetWithout(m -> ties.contains(m.element())
                || isInjection(m) && ties.stream().anyMatch(tie -> isAt(m, tie.getBus1()) || isAt(m, tie.getBus2())));
    }

    @Test
    void estimatesTwoIslandsEachFromItsOwnReference() {
        List<LfMeasurement> measurements = withNoiseFreeValues(describeTwoIslands());

        WlsResult result = estimateFromFlat(measurements);

        LfObservability observability = result.getObservability();
        assertFalse(observability.isFullyObservable(), "every bus is determined, and the angle of one island against the other is not");
        assertEquals(2, observability.getIslands().size());
        assertTrue(observability.getIslands().stream().allMatch(island -> island.status() == LfObservability.IslandStatus.OBSERVABLE));
        assertEquals(3, observability.getUnobservableBranchIds().size());

        assertEquals(WlsResult.Status.ESTIMATED, result.getStatus(), result.getStatusText());
        assertEquals(14, result.getBusResults().size());
        assertEquals(2, result.getReferenceBusIds().size());
        assertEquals(0, result.getObjectiveFunctionValue(), 1e-12);
        assertEquals(lfNetwork.getBranches().size() - 3, result.getBranchResults().size());
        for (LfObservability.Island island : observability.getIslands()) {
            double reference = trueAngle[lfNetwork.getBusById(island.referenceBusId()).getNum()];
            for (String busId : island.busIds()) {
                LfBus bus = lfNetwork.getBusById(busId);
                assertEquals(trueV[bus.getNum()] * bus.getNominalV(), busResult(result, busId).v(), 1e-6);
                assertEquals(Math.toDegrees(trueAngle[bus.getNum()] - reference), busResult(result, busId).angle(), 1e-6,
                        "angles compare inside an island, from its reference");
            }
        }
    }

    /** The readings of two islands, with one reading at a bus of each of the given islands moved far enough to overflow its iteration. */
    private List<LfMeasurement> twoIslandsWithAReadingSpoiled(int... islandNumbers) {
        List<LfMeasurement> measurements = withNoiseFreeValues(describeTwoIslands());
        List<LfObservability.Island> islands = ObservabilityAnalysis.analyse(lfNetwork, measurements).getIslands();
        for (int number : islandNumbers) {
            List<String> busIds = islands.get(number - 1).busIds();
            List<LfMeasurement> exact = measurements;
            int reading = IntStream.range(0, exact.size())
                    .filter(i -> exact.get(i).element() instanceof LfBus bus && busIds.contains(bus.getId()))
                    .findFirst()
                    .orElseThrow();
            measurements = moveOneReading(exact, reading, 1e300);
        }
        return measurements;
    }

    @Test
    void estimatesTheOtherIslandWhereOneGivesNoEstimate() {
        WlsResult result = estimateFromFlat(twoIslandsWithAReadingSpoiled(2));

        assertEquals(List.of(WlsResult.Status.ESTIMATED, WlsResult.Status.FAILED),
                result.getIslandResults().stream().map(WlsResult.IslandResult::status).toList(), "each island is solved on its own");
        assertEquals(WlsResult.Status.ESTIMATED, result.getStatus(), "the estimate of the island that gave one stands");
        assertTrue(result.getStatusText().contains("1 of 2 observable islands gave no estimate"), result.getStatusText());
        LfObservability.Island sound = result.getObservability().getIslands().get(0);
        assertEquals(sound.busIds(), result.getBusResults().stream().map(WlsResult.BusResult::busId).toList(), "and covers that island only");
        assertEquals(List.of(sound.referenceBusId()), result.getReferenceBusIds());
        assertEquals(0, result.getObjectiveFunctionValue(), 1e-12, "no reading of the other island is counted");
        for (String busId : sound.busIds()) {
            LfBus bus = lfNetwork.getBusById(busId);
            assertEquals(trueV[bus.getNum()] * bus.getNominalV(), busResult(result, busId).v(), 1e-6);
        }
    }

    @Test
    void endsAsItsLargestIslandDidWhereNoIslandGivesAnEstimate() {
        WlsResult result = estimateFromFlat(twoIslandsWithAReadingSpoiled(1, 2));

        List<LfObservability.Island> islands = result.getObservability().getIslands();
        LfObservability.Island largest = islands.get(0).busIds().size() >= islands.get(1).busIds().size() ? islands.get(0) : islands.get(1);
        assertEquals(WlsResult.Status.FAILED, result.getStatus());
        assertTrue(result.getStatusText().contains("2 of 2 observable islands gave no estimate"), result.getStatusText());
        assertTrue(result.getStatusText().contains("island " + largest.number() + " with " + largest.busIds().size() + " buses"), result.getStatusText());
        assertTrue(result.getBusResults().isEmpty());
        assertTrue(result.getReferenceBusIds().isEmpty());
    }

    @Test
    void estimatesNothingOfAPartlyObservableNetworkWhenToldToSkipIt() {
        WlsStateEstimator estimator = new WlsStateEstimator(lfNetwork, withNoiseFreeValues(describeTwoIslands()));

        WlsResult result = estimator.estimate(new WlsParameters(), UnobservablePolicy.SKIP_COMPONENT);

        assertEquals(WlsResult.Status.UNOBSERVABLE, result.getStatus());
        assertTrue(result.getStatusText().contains("2 observable islands"), result.getStatusText());
        assertTrue(result.getBusResults().isEmpty());
        assertEquals(2, result.getObservability().getIslands().size(), "what is observable is reported all the same");
    }

    @Test
    void refusesAPartlyObservableNetworkWhenToldToThrow() {
        WlsStateEstimator estimator = new WlsStateEstimator(lfNetwork, withNoiseFreeValues(describeTwoIslands()));
        WlsParameters parameters = new WlsParameters();

        PowsyblException refused = assertThrows(PowsyblException.class, () -> estimator.estimate(parameters, UnobservablePolicy.THROW));

        assertTrue(refused.getMessage().contains("3 branches unobservable"), refused.getMessage());
    }

    @Test
    void needsAVoltageReadingToSettleTheMagnitudesOfAnIsland() {
        List<LfMeasurement> measurements = redundantSetWithout(m -> m.type() == AcEquationType.BUS_TARGET_V);

        LfObservability observability = ObservabilityAnalysis.analyse(lfNetwork, measurements);

        assertTrue(observability.getIslands().stream().noneMatch(island -> island.status() == LfObservability.IslandStatus.OBSERVABLE),
                "flows and injections settle differences, and the analysis does not count on shunt admittance for the level");
        assertEquals(1, observability.getIslands().size(), "buses that are not observable are reported as one stretch");

        List<LfMeasurement> withOne = new ArrayList<>(measurements);
        withOne.add(LfMeasurement.of(AcEquationType.BUS_TARGET_V, lfNetwork.getBuses().get(3), 1, 0.004));
        LfObservability levelled = ObservabilityAnalysis.analyse(lfNetwork, withOne, true);
        assertTrue(levelled.isFullyObservable());
        assertEquals(Optional.of(false), levelled.isRedundant(withOne.size() - 1), "the one voltage reading cannot be spared");
    }

    @Test
    void startsFromAFlatProfileWhenGivenNoStart() {
        WlsStateEstimator estimator = new WlsStateEstimator(lfNetwork,
                withNoiseFreeValues(describeRedundantMeterSet()));

        WlsResult result = estimator.estimate();

        assertEquals(WlsResult.Status.ESTIMATED, result.getStatus(), result.getStatusText());
    }

    @Test
    void startsFromADcLoadFlowWhenGivenThatInitializer() {
        List<LfMeasurement> measurements = withNoiseFreeValues(describeRedundantMeterSet());
        WlsStateEstimator estimator = new WlsStateEstimator(lfNetwork, measurements);

        estimator.init(new DcValueVoltageInitializer(new LfNetworkParameters(), false,
                LoadFlowParameters.BalanceType.PROPORTIONAL_TO_GENERATION_P_MAX, true, DcApproximationType.IGNORE_R,
                new DenseMatrixFactory(), 1));
        WlsResult result = estimator.estimate();

        assertEquals(WlsResult.Status.ESTIMATED, result.getStatus(), result.getStatusText());
        for (LfBus bus : lfNetwork.getBuses()) {
            assertEquals(trueV[bus.getNum()] * bus.getNominalV(), busResult(result, bus.getId()).v(), 1e-6);
        }
    }

    @Test
    void refusesABranchWhoseImpedanceItCannotResolve() {
        Network network = IeeeCdfNetworkFactory.create14();
        network.getLine("L1-2-1").setR(0).setX(0);
        solveAndLoad(network);
        List<LfMeasurement> measurements = describeRedundantMeterSet();

        PowsyblException refused = assertThrows(PowsyblException.class, () -> new WlsStateEstimator(lfNetwork, measurements));

        assertTrue(refused.getMessage().contains("L1-2-1"), refused.getMessage());
        assertTrue(refused.getMessage().contains("setMinImpedance"), "the message says how the network can be estimated");
    }

    @Test
    void readsTheLiveEndOfABranchOpenAtTheOther() {
        Network network = IeeeCdfNetworkFactory.create14();
        Line line = network.getLine("L1-2-1");
        line.getTerminal2().disconnect();
        LoadFlow.Runner runner = new LoadFlow.Runner(new OpenLoadFlowProvider(new DenseMatrixFactory()));
        assertTrue(runner.run(network, new LoadFlowParameters()).isFullyConverged());

        LfNetwork lf = Networks.load(network, new FirstSlackBusSelector()).get(0);
        LfBranch halfOpen = lf.getBranchById("L1-2-1");

        // the line still charges from the end that is connected, and a meter there reads it
        WlsStateEstimator probe = new WlsStateEstimator(lf, List.of(
                LfMeasurement.of(AcEquationType.BRANCH_TARGET_P1, halfOpen, 0, 0.01),
                LfMeasurement.of(AcEquationType.BRANCH_TARGET_Q1, halfOpen, 0, 0.01)));
        probe.init(new PreviousValueVoltageInitializer());
        double[] predicted = probe.evaluate();

        assertEquals(line.getTerminal1().getP() / PerUnit.SB, predicted[0], 1e-6);
        assertEquals(line.getTerminal1().getQ() / PerUnit.SB, predicted[1], 1e-6);
        assertNotEquals(0, predicted[1], 1e-3, "the charging of an open line is not nothing");

        List<LfMeasurement> atTheOpenEnd = List.of(LfMeasurement.of(AcEquationType.BRANCH_TARGET_P2, halfOpen, 0, 0.01));
        assertThrows(IllegalArgumentException.class, () -> new WlsStateEstimator(lf, atTheOpenEnd));
    }

    @Test
    void readsTheChargingCurrentAtTheLiveEndOfAnOpenBranch() {
        Line line = openAtSide2(true);
        List<LfMeasurement> described = describeRedundantMeterSet();
        described.add(LfMeasurement.of(AcEquationType.BRANCH_TARGET_I1, lfNetwork.getBranchById(line.getId()), 0, 0.05));

        WlsResult result = estimateFromFlat(withNoiseFreeValues(described));

        assertEquals(WlsResult.Status.ESTIMATED, result.getStatus(), result.getStatusText());
        WlsResult.MeasurementResult current = result.getMeasurementResults().get(described.size() - 1);
        assertEquals(line.getTerminal1().getI(), current.estimatedValue(), 1e-3);
        assertTrue(current.estimatedValue() > 1, "the charging of an open line is a current a meter reads");
    }

    @Test
    void estimatesWithACurrentReadingOnAnOpenBranchThatCarriesNone() {
        Line line = openAtSide2(false);
        List<LfMeasurement> described = describeRedundantMeterSet();
        described.add(LfMeasurement.of(AcEquationType.BRANCH_TARGET_I1, lfNetwork.getBranchById(line.getId()), 0, 0.05));

        WlsResult result = estimateFromFlat(withNoiseFreeValues(described));

        assertEquals(WlsResult.Status.ESTIMATED, result.getStatus(), result.getStatusText());
        for (LfBus bus : lfNetwork.getBuses()) {
            assertEquals(trueV[bus.getNum()] * bus.getNominalV(), busResult(result, bus.getId()).v(), 1e-6);
        }
        WlsResult.MeasurementResult current = result.getMeasurementResults().get(described.size() - 1);
        assertEquals(0, current.estimatedValue(), 0, "a branch without shunt admittance carries nothing once it is open");
        assertEquals(0, current.residual(), 0);
    }

    @Test
    void leavesACurrentReadWhereNoneCanFlowWhollyInItsResidual() {
        Line line = openAtSide2(false);
        List<LfMeasurement> measurements = withNoiseFreeValues(describeRedundantMeterSet());
        measurements.add(LfMeasurement.of(AcEquationType.BRANCH_TARGET_I1, lfNetwork.getBranchById(line.getId()), 0.1, 0.05));

        WlsResult result = estimateFromFlat(measurements);

        assertEquals(WlsResult.Status.ESTIMATED, result.getStatus(), result.getStatusText());
        for (LfBus bus : lfNetwork.getBuses()) {
            assertEquals(trueV[bus.getNum()] * bus.getNominalV(), busResult(result, bus.getId()).v(), 1e-6,
                    "no state explains the reading any better, so it must not move one");
        }
        WlsResult.MeasurementResult current = result.getMeasurementResults().get(measurements.size() - 1);
        assertEquals(1, current.redundancy(), 1e-12);
        assertEquals(0.1 / 0.05, current.normalizedResidual(), 1e-9);
    }

    /** Opens a line of the 14 bus network at its second end, with or without its charging, and solves it. */
    private Line openAtSide2(boolean charging) {
        Network network = IeeeCdfNetworkFactory.create14();
        Line line = network.getLine("L1-2-1");
        if (!charging) {
            line.setG1(0).setB1(0).setG2(0).setB2(0);
        }
        line.getTerminal2().disconnect();
        solveAndLoad(network);
        return line;
    }

    @Test
    void callsADivergingIterationFailedRatherThanUnconverged() {
        // 500 MW into every branch at side 1 at once, which no state can produce: that violates
        // Kirchhoff at every bus, and Gauss-Newton walks away from it rather than settling
        List<LfMeasurement> measurements = new ArrayList<>();
        for (LfBus bus : lfNetwork.getBuses()) {
            measurements.add(LfMeasurement.of(AcEquationType.BUS_TARGET_V, bus, 1.0, 0.004));
        }
        for (LfBranch branch : lfNetwork.getBranches()) {
            if (branch.getBus1() == null || branch.getBus2() == null) {
                continue;
            }
            measurements.add(LfMeasurement.of(AcEquationType.branchTargetP(TwoSides.ONE), branch, 5, 0.01));
            measurements.add(LfMeasurement.of(AcEquationType.branchTargetQ(TwoSides.ONE), branch, 5, 0.01));
        }

        // every step applied whole: the step limit exists to keep a run like this one from diverging
        WlsStateEstimator estimator = new WlsStateEstimator(lfNetwork, measurements);
        WlsResult result = estimator.estimate(new WlsParameters(WlsParameters.DEFAULT_MAX_ITERATIONS,
                WlsParameters.DEFAULT_TOLERANCE, Double.POSITIVE_INFINITY, true));

        assertEquals(WlsResult.Status.FAILED, result.getStatus(),
                "a run walking away from the answer is a different outcome from one closing in slowly");
        assertTrue(result.getIterationCount() < WlsParameters.DEFAULT_MAX_ITERATIONS,
                "divergence must be caught rather than left to exhaust the iteration cap, was "
                        + result.getIterationCount());
        assertTrue(result.getStatusText().contains("diverging"), result.getStatusText());
        assertTrue(result.getBusResults().isEmpty() && result.getBranchResults().isEmpty() && result.getMeasurementResults().isEmpty(),
                "a run that failed has no state to report");
    }

    @Test
    void stopsAtTheIterationCapWithoutCallingItAFailure() {
        WlsStateEstimator estimator = new WlsStateEstimator(lfNetwork,
                withNoiseFreeValues(describeRedundantMeterSet()));
        estimator.init(new UniformValueVoltageInitializer());

        WlsResult result = estimator.estimate(new WlsParameters(1, 1e-6));

        assertEquals(WlsResult.Status.DID_NOT_CONVERGE, result.getStatus());
        assertEquals(1, result.getIterationCount());
        assertTrue(result.getStatusText().isEmpty(), "running out of iterations needs no explaining");
        assertTrue(busResult(result, "VL2_0").vStandardDeviation() > 0,
                "the accuracy follows from where the meters are, so it survives a run that stopped"
                        + " short of the answer");
    }

    @Test
    void namesAFailureOfNumbersWhereThePlacementIsSound() {
        // the readings are placed to determine everything, and the solver reports a singular gain matrix all the same
        WlsSolverFactory singular = new WlsSolverFactory() {
            @Override
            public String getName() {
                return "SINGULAR";
            }

            @Override
            public WlsSolver create(WlsProblem problem, JacobianMatrix<AcVariableType, AcEquationType> jacobian,
                                    WlsParameters parameters) {
                return new WlsSolver() {
                    @Override
                    public String getName() {
                        return "SINGULAR";
                    }

                    @Override
                    public WlsSolverResult run() {
                        return new WlsSolverResult(WlsSolverStatus.SINGULAR_GAIN_MATRIX, "The gain matrix could not be decomposed", 0);
                    }

                    @Override
                    public GainFactorization factorizeGain(Matrix scaledJacobian) {
                        return new LuGainFactorization(scaledJacobian);
                    }
                };
            }
        };
        WlsStateEstimator estimator = new WlsStateEstimator(lfNetwork,
                withNoiseFreeValues(describeRedundantMeterSet()), new SparseMatrixFactory(), singular);

        WlsResult result = estimator.estimate();

        assertEquals(WlsResult.Status.UNOBSERVABLE, result.getStatus());
        assertTrue(result.getObservability().isFullyObservable());
        assertTrue(result.getStatusText().contains("numerical"), result.getStatusText());
        assertTrue(result.getBusResults().isEmpty(), "nothing was estimated");
    }

    @Test
    void callsARunThatLeavesTheFiniteNumbersFailed() {
        List<LfMeasurement> measurements = moveOneReading(
                withNoiseFreeValues(describeRedundantMeterSet()), 1, 1e300);

        WlsResult result = estimateFromFlat(measurements);

        assertEquals(WlsResult.Status.FAILED, result.getStatus(),
                "an overflow must stop the run rather than carry a NaN state to the iteration cap");
        assertTrue(result.getStatusText().contains("not a finite number"), result.getStatusText());
        assertTrue(result.getIterationCount() < WlsParameters.DEFAULT_MAX_ITERATIONS);
    }

    @Test
    void neverMistakesRoundOffAtTheMinimumForDivergence() {
        // noisy readings leave a real minimum, and a tolerance no iteration can reach keeps the run
        // going after it, where the objective moves by round-off alone
        List<LfMeasurement> described = describeRedundantMeterSet();
        WlsStateEstimator probe = new WlsStateEstimator(lfNetwork, described);
        probe.init(new PreviousValueVoltageInitializer());
        double[] exact = probe.evaluate();
        for (int seed = 0; seed < 20; seed++) {
            Random random = new Random(seed);
            List<LfMeasurement> noisy = new ArrayList<>(described.size());
            for (int i = 0; i < described.size(); i++) {
                LfMeasurement m = described.get(i);
                noisy.add(new LfMeasurement(m.type(), m.element(),
                        exact[i] + random.nextGaussian() * m.sigmaPu(), m.sigmaPu(), m.sourceMeasurementIds()));
            }
            WlsStateEstimator estimator = new WlsStateEstimator(lfNetwork, noisy);
            estimator.init(new UniformValueVoltageInitializer());

            WlsResult result = estimator.estimate(new WlsParameters(60, 1e-15));

            assertNotEquals(WlsResult.Status.FAILED, result.getStatus(),
                    "seed " + seed + ": " + result.getStatusText());
        }
    }

    @Test
    void estimatesAlongsideAReadingNoUnknownCanMove() {
        Network network = Network.create("one-bus", "test");
        VoltageLevel vl = network.newSubstation().setId("S").add()
                .newVoltageLevel().setId("VL").setNominalV(100).setTopologyKind(TopologyKind.BUS_BREAKER).add();
        vl.getBusBreakerView().newBus().setId("B").add();
        vl.newLoad().setId("L").setBus("B").setConnectableBus("B").setP0(10).setQ0(0).add();
        LfNetwork oneBus = Networks.load(network, new FirstSlackBusSelector()).get(0);
        LfBus bus = oneBus.getBuses().get(0);
        // an injection is the sum of branch and shunt terms, and this bus has neither, so the
        // reading reaches no unknown and its column of the Jacobian is empty. It is ordered ahead of
        // the voltage reading's column, which is the gap a sparse matrix does not close by itself.
        List<LfMeasurement> measurements = List.of(
                LfMeasurement.of(AcEquationType.BUS_TARGET_P, bus, 0.1, 0.01),
                LfMeasurement.of(AcEquationType.BUS_TARGET_V, bus, 1.02, 0.004));

        WlsStateEstimator estimator = new WlsStateEstimator(oneBus, measurements);
        estimator.init(new UniformValueVoltageInitializer());
        WlsResult result = estimator.estimate();

        assertEquals(WlsResult.Status.ESTIMATED, result.getStatus(), result.getStatusText());
        assertEquals(102, result.getBusResults().get(0).v(), 1e-9);
        WlsResult.MeasurementResult injection = result.getMeasurementResults().get(0);
        assertEquals(1, injection.redundancy(), 1e-12,
                "the estimate cannot move a reading nothing depends on, so all of its variance survives");
    }
}
