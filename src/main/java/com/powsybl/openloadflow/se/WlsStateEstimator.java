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
import com.powsybl.math.matrix.Matrix;
import com.powsybl.math.matrix.MatrixException;
import com.powsybl.math.matrix.MatrixFactory;
import com.powsybl.math.matrix.SparseMatrixFactory;
import com.powsybl.openloadflow.ac.equations.AcEquationType;
import com.powsybl.openloadflow.ac.equations.AcStateVectorUtil;
import com.powsybl.openloadflow.ac.equations.AcVariableType;
import com.powsybl.openloadflow.equations.Equation;
import com.powsybl.openloadflow.equations.EquationSystem;
import com.powsybl.openloadflow.equations.JacobianMatrix;
import com.powsybl.openloadflow.equations.SingleEquationTerm;
import com.powsybl.openloadflow.equations.Variable;
import com.powsybl.openloadflow.network.LfBranch;
import com.powsybl.openloadflow.network.LfBus;
import com.powsybl.openloadflow.network.LfElement;
import com.powsybl.openloadflow.network.LfNetwork;
import com.powsybl.openloadflow.network.util.UniformValueVoltageInitializer;
import com.powsybl.openloadflow.network.util.VoltageInitializer;
import com.powsybl.openloadflow.se.equations.MeasurementEquations;
import com.powsybl.openloadflow.se.solver.GainFactorization;
import com.powsybl.openloadflow.se.solver.GaussNewtonFactory;
import com.powsybl.openloadflow.se.solver.WlsParameters;
import com.powsybl.openloadflow.se.solver.WlsProblem;
import com.powsybl.openloadflow.se.solver.WlsSolver;
import com.powsybl.openloadflow.se.solver.WlsSolverFactory;
import com.powsybl.openloadflow.se.solver.WlsSolverResult;
import com.powsybl.openloadflow.se.solver.WlsSolverStatus;
import com.powsybl.openloadflow.util.PerUnit;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Objects;

/**
 * AC weighted-least-squares state estimator. It builds the measurement model of a set of readings
 * in the load flow's {@code EquationSystem}, asks {@link ObservabilityAnalysis} which islands of
 * the network they determine, hands the minimization over each island to a {@link WlsSolver}, and
 * reports the state of the islands that gave one with the accuracy the readings allow.
 *
 * @author Šime Pavlić {@literal <sime.pavlic at kickstage.com>}
 */
public class WlsStateEstimator {

    private static final Logger LOGGER = LoggerFactory.getLogger(WlsStateEstimator.class);

    /**
     * Redundancy below which a measurement counts as critical. Round-off keeps a critical
     * measurement's redundancy slightly above zero, and its normalized residual would be noise.
     */
    public static final double MINIMUM_TESTABLE_REDUNDANCY = 1e-9;

    /**
     * The smallest branch impedance the estimator accepts, per unit. A branch enters the gain
     * matrix with its admittance squared, so below this the rest of the network no longer registers
     * against it and the iteration diverges. A network holding such a branch is estimated by
     * loading it with {@code LfNetworkParameters.setMinImpedance(true)} and at least this value as
     * the low impedance threshold.
     */
    public static final double MINIMUM_BRANCH_IMPEDANCE = 1e-6;

    private final LfNetwork network;

    private final List<LfMeasurement> measurements;

    private final MatrixFactory matrixFactory;

    private final WlsSolverFactory solverFactory;

    private final EquationSystem<AcVariableType, AcEquationType> equationSystem;

    /** The equation of each reading, in reading order. */
    private final List<Equation<AcVariableType, AcEquationType>> equations;

    private LfObservability observability;

    /** What the last estimation reports on: the readings and the variables of the islands that hold a state. */
    private WlsProblem problem;

    private Matrix gain;

    public WlsStateEstimator(LfNetwork network, List<LfMeasurement> measurements) {
        this(network, measurements, new SparseMatrixFactory());
    }

    public WlsStateEstimator(LfNetwork network, List<LfMeasurement> measurements, MatrixFactory matrixFactory) {
        this(network, measurements, matrixFactory, new GaussNewtonFactory());
    }

    public WlsStateEstimator(LfNetwork network, List<LfMeasurement> measurements, MatrixFactory matrixFactory,
                             WlsSolverFactory solverFactory) {
        this.network = Objects.requireNonNull(network);
        this.measurements = List.copyOf(Objects.requireNonNull(measurements));
        this.matrixFactory = Objects.requireNonNull(matrixFactory);
        this.solverFactory = Objects.requireNonNull(solverFactory);
        this.equationSystem = new EquationSystem<>(AcEquationType.class, network);
        checkBranchImpedances(network);

        equations = new ArrayList<>(this.measurements.size());
        for (LfMeasurement measurement : this.measurements) {
            LfElement element = measurement.element();
            AcEquationType type = measurement.type();
            equations.add(equationSystem.getEquation(element.getNum(), type).orElseGet(
                    () -> equationSystem.createEquation(element, type)
                            .addTerms(MeasurementEquations.terms(type, element, equationSystem.getVariableSet()))));
        }
    }

    private static void checkBranchImpedances(LfNetwork network) {
        for (LfBranch branch : network.getBranches()) {
            double z = branch.getPiModel().getZ();
            // the load flow's own cut to a minimum impedance lands within round-off of it
            if ((branch.getBus1() != null || branch.getBus2() != null) && z < MINIMUM_BRANCH_IMPEDANCE * (1 - 1e-9)) {
                throw new PowsyblException("Branch " + branch.getId() + " has an impedance of " + z + " per unit, below the "
                        + MINIMUM_BRANCH_IMPEDANCE + " a state estimation can resolve. Load the network with a minimum impedance"
                        + " (LfNetworkParameters.setMinImpedance) and a low impedance threshold of at least that");
            }
        }
    }

    /** The measurement model, for anything that needs the equations themselves. */
    public EquationSystem<AcVariableType, AcEquationType> getEquationSystem() {
        return equationSystem;
    }

    /**
     * Sets the state the iteration starts from, with one of the load flow's own initializers:
     * {@code UniformValueVoltageInitializer} for a flat start, {@code PreviousValueVoltageInitializer}
     * for the voltages the network already holds.
     */
    public void init(VoltageInitializer initializer) {
        Objects.requireNonNull(initializer);
        initializer.prepare(network, ReportNode.NO_OP);
        AcStateVectorUtil.initStateVector(network, equationSystem, initializer);
    }

    private int row(LfBus bus, AcVariableType type) {
        return equationSystem.getVariableSet().getVariable(bus.getNum(), type).getRow();
    }

    /**
     * Which part of the network the readings determine, from where they are. It does not depend
     * on what they read, so it is worked out once. The critical readings are not part of it, and
     * {@link ObservabilityAnalysis#analyse(LfNetwork, List, boolean)} gives them.
     */
    public LfObservability getObservability() {
        if (observability == null) {
            observability = ObservabilityAnalysis.analyse(network, measurements);
        }
        return observability;
    }

    /** The bus of a reading, or an end of its branch, which for a relevant reading lies in the island of the other. */
    private static LfBus busOf(LfMeasurement measurement) {
        if (measurement.element() instanceof LfBranch branch) {
            return branch.getBus1() != null ? branch.getBus1() : branch.getBus2();
        }
        return (LfBus) measurement.element();
    }

    /** What the meters are predicted to read at the current state, per unit, in measurement order. */
    public double[] evaluate() {
        double[] predicted = new double[equations.size()];
        for (int i = 0; i < predicted.length; i++) {
            predicted[i] = equations.get(i).eval();
        }
        return predicted;
    }

    public WlsResult estimate() {
        return estimate(new WlsParameters());
    }

    /** Estimates the observable islands, which is the whole network where the readings determine all of it. */
    public WlsResult estimate(WlsParameters parameters) {
        return estimate(parameters, UnobservablePolicy.ESTIMATE_OBSERVABLE_ISLANDS);
    }

    /**
     * Starts from a flat profile unless {@link #init} set another start. Each observable island is
     * solved on its own, so one that gives no estimate does not take the others with it.
     *
     * @param parameters the settings of the iteration, applied to each island
     * @param policy     what to do where the readings leave part of the network undetermined
     * @return the estimate, which covers the islands that hold a state
     * @throws PowsyblException if the network is not fully observable and the policy is to refuse
     */
    public WlsResult estimate(WlsParameters parameters, UnobservablePolicy policy) {
        Objects.requireNonNull(parameters);
        Objects.requireNonNull(policy);
        gain = null;
        LfObservability observed = getObservability();
        boolean whole = observed.isFullyObservable();
        if (!whole && policy == UnobservablePolicy.THROW) {
            throw new PowsyblException(observed.describe());
        }
        if (equationSystem.getStateVector().get() == null) {
            init(new UniformValueVoltageInitializer());
        }
        List<LfObservability.Island> islands = whole || policy == UnobservablePolicy.ESTIMATE_OBSERVABLE_ISLANDS
                ? observed.getIslands().stream().filter(island -> island.status() == LfObservability.IslandStatus.OBSERVABLE).toList()
                : List.of();
        boolean[] kept = new boolean[observed.getIslands().size() + 1];
        if (islands.isEmpty()) {
            problem = formulate(kept);
            return buildResult(WlsResult.Status.UNOBSERVABLE, observed.describe(), List.of(), null, null);
        }

        try (JacobianMatrix<AcVariableType, AcEquationType> jacobian =
                     new JacobianMatrix<>(equationSystem, matrixFactory)) {
            List<WlsResult.IslandResult> islandResults = new ArrayList<>(islands.size());
            for (LfObservability.Island island : islands) {
                WlsResult.IslandResult islandResult = estimateIsland(island, jacobian, parameters);
                islandResults.add(islandResult);
                kept[island.number()] = holdsAState(islandResult.status());
            }
            problem = formulate(kept);
            WlsResult.Status status = statusOf(islandResults);
            String statusText = describe(islandResults);
            if (problem.getUnknownCount() == 0) {
                return buildResult(status, statusText, islandResults, null, null);
            }
            // a solver's last linearization is one step behind the final state and may have left readings out
            WlsProblem.ScaledJacobian linearization = problem.scaleJacobian(jacobian.getMatrix(), true);
            if (!linearization.finite()) {
                return buildResult(status, statusText, islandResults, null, null);
            }
            // a dense LU decomposes lazily, so a singular gain can also throw from the solves inside
            try (GainFactorization factorization = solverFactory.create(problem, jacobian, parameters).factorizeGain(linearization.matrix())) {
                gain = factorization.getGainMatrix();
                return buildResult(status, statusText, islandResults, factorization, linearization.matrix());
            } catch (MatrixException e) {
                LOGGER.debug("Gain matrix of network {} could not be factorized, so the estimate carries"
                        + " no accuracy: {}", network, e.getMessage());
                return buildResult(status, statusText, islandResults, null, null);
            }
        }
    }

    /** Runs the solver on one island, and puts the state back where it started when that gives no estimate. */
    private WlsResult.IslandResult estimateIsland(LfObservability.Island island, JacobianMatrix<AcVariableType, AcEquationType> jacobian,
                                                  WlsParameters parameters) {
        boolean[] alone = new boolean[observability.getIslands().size() + 1];
        alone[island.number()] = true;
        double[] start = equationSystem.getStateVector().get().clone();
        WlsSolverResult solved = solverFactory.create(formulate(alone), jacobian, parameters).run();
        WlsResult.Status status = statusOf(solved.status());
        // the analysis already vouched for the placement, so a singular gain matrix here is a matter of numbers
        String statusText = solved.status() == WlsSolverStatus.SINGULAR_GAIN_MATRIX
                ? solved.statusText() + ". Where the readings are does determine this island, so the cause is numerical"
                : solved.statusText();
        if (!holdsAState(status)) {
            equationSystem.getStateVector().set(start);
        }
        return new WlsResult.IslandResult(island.number(), status, statusText, solved.iterations());
    }

    /**
     * The problem over some of the observable islands: the readings relevant to them, and the
     * voltages of their buses less one angle each.
     *
     * @param solved per island number, whether the island takes part
     * @return the problem, which holds nothing where no island takes part
     */
    private WlsProblem formulate(boolean[] solved) {
        double[] values = new double[measurements.size()];
        double[] standardDeviations = new double[values.length];
        boolean[] included = new boolean[values.length];
        for (int i = 0; i < values.length; i++) {
            values[i] = measurements.get(i).valuePu();
            standardDeviations[i] = measurements.get(i).sigmaPu();
            included[i] = observability.isRelevant(i) && solved[observability.observableIsland(busOf(measurements.get(i)))];
        }
        boolean[] unknown = new boolean[equationSystem.getIndex().getRowCount()];
        for (Variable<AcVariableType> variable : equationSystem.getIndex().getSortedVariablesToFind()) {
            LfBus bus = network.getBus(variable.getElementNum());
            boolean pinned = variable.getType() == AcVariableType.BUS_PHI && observability.isReference(bus);
            unknown[variable.getRow()] = solved[observability.observableIsland(bus)] && !pinned;
        }
        return new WlsProblem(equationSystem, equations, values, standardDeviations, included, unknown, matrixFactory);
    }

    private static WlsResult.Status statusOf(WlsSolverStatus status) {
        return switch (status) {
            case CONVERGED -> WlsResult.Status.ESTIMATED;
            case MAX_ITERATION_REACHED -> WlsResult.Status.DID_NOT_CONVERGE;
            case SINGULAR_GAIN_MATRIX -> WlsResult.Status.UNOBSERVABLE;
            case SOLVER_FAILED -> WlsResult.Status.FAILED;
        };
    }

    /** Whether an island that ended this way has a state to report: the one it converged on, or the one the cap stopped it at. */
    private static boolean holdsAState(WlsResult.Status status) {
        return status == WlsResult.Status.ESTIMATED || status == WlsResult.Status.DID_NOT_CONVERGE;
    }

    /**
     * The status of the islands that hold a state, where any does. Otherwise that of the largest
     * island, which has the most to say about why nothing was estimated.
     */
    private WlsResult.Status statusOf(List<WlsResult.IslandResult> islandResults) {
        if (islandResults.stream().noneMatch(island -> holdsAState(island.status()))) {
            return largest(islandResults).status();
        }
        return islandResults.stream().anyMatch(island -> island.status() == WlsResult.Status.DID_NOT_CONVERGE)
                ? WlsResult.Status.DID_NOT_CONVERGE
                : WlsResult.Status.ESTIMATED;
    }

    /** Names the islands that gave no estimate, and says why the largest of them did not. */
    private String describe(List<WlsResult.IslandResult> islandResults) {
        List<WlsResult.IslandResult> leftOut = islandResults.stream().filter(island -> !holdsAState(island.status())).toList();
        if (leftOut.isEmpty()) {
            return "";
        }
        WlsResult.IslandResult largest = largest(leftOut);
        if (islandResults.size() == 1) {
            return largest.statusText();
        }
        return leftOut.size() + " of " + islandResults.size() + " observable islands gave no estimate and "
                + (leftOut.size() == 1 ? "is" : "are") + " left out. The largest, island " + largest.islandNumber() + " with "
                + busCount(largest) + " buses, ended " + largest.status() + ": " + largest.statusText();
    }

    private WlsResult.IslandResult largest(List<WlsResult.IslandResult> islandResults) {
        return Collections.max(islandResults, Comparator.comparingInt(this::busCount));
    }

    private int busCount(WlsResult.IslandResult islandResult) {
        return observability.getIslands().get(islandResult.islandNumber() - 1).busIds().size();
    }

    /**
     * The gain matrix H^T W H at the final state, over the unknowns of the islands that hold a
     * state. Null before {@link #estimate}, where no island does and where it could not be factorized.
     */
    public Matrix getGainMatrix() {
        return gain;
    }

    /**
     * The diagonal of G^-1, one solve per unknown, without forming the inverse.
     */
    private double[] estimateVariances(GainFactorization factorization) {
        int unknownCount = problem.getUnknownCount();
        double[] variance = new double[unknownCount];
        if (factorization == null) {
            Arrays.fill(variance, Double.NaN);
            return variance;
        }
        for (int column = 0; column < unknownCount; column++) {
            double[] unit = new double[unknownCount];
            unit[column] = 1;
            factorization.solve(unit);
            variance[column] = unit[column];
        }
        return variance;
    }

    /**
     * The diagonal of {@code H G^-1 H^T}, per equation.
     */
    private double[] propagatedVariances(GainFactorization factorization, Matrix scaledJacobian) {
        double[] propagated = new double[problem.getEquationCount()];
        if (factorization == null) {
            Arrays.fill(propagated, Double.NaN);
            return propagated;
        }
        int unknownCount = problem.getUnknownCount();
        for (int column = 0; column < propagated.length; column++) {
            double[] row = new double[unknownCount];
            scaledJacobian.iterateNonZeroValueOfColumn(column, (r, ignored, value) -> row[r] = value);
            double[] solved = row.clone();
            factorization.solve(solved);
            double quadraticForm = 0;
            for (int i = 0; i < unknownCount; i++) {
                quadraticForm += row[i] * solved[i];
            }
            // the column carries the scaling of its own weight, which this takes back out
            propagated[column] = quadraticForm / problem.getEquationWeight(column);
        }
        return propagated;
    }

    /**
     * The state is in per unit and radians indexed by the equation system; the result is in the
     * units and identifiers IIDM uses. It covers the islands that hold a state: their buses, the
     * branches inside one of them and the readings that took part. Accuracies are {@code NaN} and
     * residuals untestable without a factorized gain matrix.
     */
    private WlsResult buildResult(WlsResult.Status status, String statusText, List<WlsResult.IslandResult> islandResults,
                                  GainFactorization factorization, Matrix scaledJacobian) {
        double[] x = equationSystem.getStateVector().get();
        double[] variance = estimateVariances(factorization);

        List<WlsResult.BusResult> busResults = new ArrayList<>();
        List<String> referenceBusIds = new ArrayList<>();
        for (LfBus bus : network.getBuses()) {
            if (!isReported(bus)) {
                continue;
            }
            int v = row(bus, AcVariableType.BUS_V);
            int phi = row(bus, AcVariableType.BUS_PHI);
            busResults.add(new WlsResult.BusResult(bus.getId(), bus.getVoltageLevelId(),
                    x[v] * bus.getNominalV(),
                    // no reading involves the angle of a bus that is an island by itself, and its own reference
                    phi >= 0 ? Math.toDegrees(x[phi]) : 0,
                    standardDeviation(variance, v) * bus.getNominalV(),
                    Math.toDegrees(standardDeviation(variance, phi))));
            if (observability.isReference(bus)) {
                referenceBusIds.add(bus.getId());
            }
        }

        List<WlsResult.BranchResult> branchResults = new ArrayList<>();
        for (LfBranch branch : network.getBranches()) {
            if (observability.isObservable(branch) && isReported(branch.getBus1())) {
                branchResults.add(new WlsResult.BranchResult(branch.getId(),
                        flow(branch, AcEquationType.BRANCH_TARGET_P1), flow(branch, AcEquationType.BRANCH_TARGET_Q1),
                        flow(branch, AcEquationType.BRANCH_TARGET_P2), flow(branch, AcEquationType.BRANCH_TARGET_Q2)));
            }
        }

        List<WlsResult.MeasurementResult> measurementResults = buildMeasurementResults(factorization, scaledJacobian);
        double objective = 0;
        for (WlsResult.MeasurementResult measurementResult : measurementResults) {
            objective += measurementResult.weightedSquaredResidual();
        }

        int iterations = islandResults.stream().mapToInt(WlsResult.IslandResult::iterationCount).max().orElse(0);
        return new WlsResult(status, statusText, iterations, referenceBusIds, objective,
                problem.getReadingCount() - problem.getUnknownCount(), observability, islandResults, busResults, branchResults,
                measurementResults);
    }

    /** Whether the bus lies in an island that holds a state, which is where its voltage is an unknown. */
    private boolean isReported(LfBus bus) {
        return problem.getGainColumn(row(bus, AcVariableType.BUS_V)) >= 0;
    }

    /** {@code NaN} where the quantity is not an unknown, which is what a fixed angle is. */
    private double standardDeviation(double[] variance, int stateRow) {
        int column = problem.getGainColumn(stateRow);
        return column < 0 ? Double.NaN : Math.sqrt(variance[column]);
    }

    /** One branch flow at the estimated state, in MW or MVar. */
    private double flow(LfBranch branch, AcEquationType type) {
        SingleEquationTerm<AcVariableType, AcEquationType> term = MeasurementEquations.branchTerm(
                branch, type, equationSystem.getVariableSet());
        for (Variable<AcVariableType> variable : term.getVariables()) {
            if (variable.getRow() < 0) {
                return Double.NaN; // a state the measurements left undetermined
            }
        }
        term.setStateVector(equationSystem.getStateVector());
        return term.eval() * PerUnit.SB;
    }

    /**
     * Residuals normalized by {@code Omega = R - H G^-1 H^T}. {@code Omega_ii = 0} marks a critical
     * measurement, whose residual cannot be tested.
     */
    private List<WlsResult.MeasurementResult> buildMeasurementResults(GainFactorization factorization,
                                                                      Matrix scaledJacobian) {
        double[] propagated = propagatedVariances(factorization, scaledJacobian);
        double[] estimated = problem.evaluate();
        List<WlsResult.MeasurementResult> results = new ArrayList<>(measurements.size());
        for (int i = 0; i < measurements.size(); i++) {
            if (!problem.takesPart(i)) {
                continue;
            }
            LfMeasurement measurement = measurements.get(i);
            double variance = measurement.sigmaPu() * measurement.sigmaPu();
            double residualVariance = variance - propagated[problem.getEquationColumn(i)];
            double redundancy = residualVariance / variance;
            boolean testable = redundancy >= MINIMUM_TESTABLE_REDUNDANCY;
            // without a factorized gain matrix the redundancy is unknown, which is not critical
            boolean unknown = Double.isNaN(redundancy);
            double unit = unitFactor(measurement);
            double residualPu = measurement.valuePu() - estimated[i];
            results.add(new WlsResult.MeasurementResult(i,
                    measurement.element().getId(), measurement.type(), measurement.sourceMeasurementIds(),
                    measurement.valuePu() * unit,
                    estimated[i] * unit,
                    residualPu * unit,
                    measurement.sigmaPu() * unit,
                    testable ? residualPu / Math.sqrt(residualVariance) : Double.NaN,
                    testable || unknown ? redundancy : 0));
        }
        return results;
    }

    /** What a per unit value of this quantity is multiplied by to reach the unit IIDM uses. */
    private static double unitFactor(LfMeasurement measurement) {
        return switch (measurement.type()) {
            case BUS_TARGET_V -> ((LfBus) measurement.element()).getNominalV();
            case BRANCH_TARGET_I1 -> PerUnit.ib(((LfBranch) measurement.element()).getBus1().getNominalV());
            case BRANCH_TARGET_I2 -> PerUnit.ib(((LfBranch) measurement.element()).getBus2().getNominalV());
            default -> PerUnit.SB;
        };
    }
}
