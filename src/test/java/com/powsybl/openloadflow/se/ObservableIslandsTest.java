/**
 * Copyright (c) 2026, Elia Group (https://www.eliagroup.eu)
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/.
 * SPDX-License-Identifier: MPL-2.0
 */
package com.powsybl.openloadflow.se;

import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * @author Šime Pavlić {@literal <sime.pavlic at kickstage.com>}
 */
class ObservableIslandsTest {

    private static final double ZERO = 1e-7;

    private static boolean[] at(int size, int... set) {
        boolean[] flags = new boolean[size];
        for (int index : set) {
            flags[index] = true;
        }
        return flags;
    }

    private static ObservableIslands angles(int nodeCount, int[] branch1, int[] branch2, boolean[] flow, boolean[] injection) {
        return new ObservableIslands(nodeCount, branch1, branch2, List.of(new ObservableIslands.Quantities(flow, injection, null)));
    }

    @Test
    void anInjectionBetweenTwoUnmeasuredNeighborsDeterminesNothing() {
        // 0 - 1 - 2 with the injection at 1: one equation for two angle differences
        ObservableIslands islands = angles(3, new int[] {0, 1}, new int[] {1, 2}, at(2), at(3, 1));

        assertArrayEquals(new boolean[] {true, true}, islands.getUnobservableBranch());
        assertArrayEquals(new int[] {0, 1, 2}, islands.getIsland());
    }

    @Test
    void injectionsAtAllBusesButOneSpanAMeshedNetwork() {
        // a square with one diagonal
        int[] branch1 = {0, 1, 2, 3, 0};
        int[] branch2 = {1, 2, 3, 0, 2};
        ObservableIslands islands = angles(4, branch1, branch2, at(5), at(4, 0, 1, 2));

        assertArrayEquals(new boolean[5], islands.getUnobservableBranch());
        assertArrayEquals(new int[4], islands.getIsland());
        assertArrayEquals(new boolean[] {true, true, true, false}, islands.getNeeded(0).injection(),
                "three injections for three angle differences leave none to spare");
    }

    @Test
    void anInjectionReachingIntoAnUnobservedPartIsLeftOutOfItsIsland() {
        // 0 - 1 - 2 - 3: flows on 0-1 and 1-2, and an injection at 2 that would need the flow to 3
        ObservableIslands islands = angles(4, new int[] {0, 1, 2}, new int[] {1, 2, 3}, at(3, 0, 1), at(4, 2));

        assertArrayEquals(new boolean[] {false, false, false}, islands.getUnobservableBranch(),
                "two flows and the injection at 2 make three equations for three angle differences");

        ObservableIslands without = angles(4, new int[] {0, 1, 2}, new int[] {1, 2, 3}, at(3, 0), at(4, 1));
        assertArrayEquals(new boolean[] {false, false, true}, without.getUnobservableBranch(),
                "the injection at 1 settles the flow to 2, and nothing reaches 3");
        assertTrue(without.isInjectionRelevant(1));
        assertFalse(without.isInjectionRelevant(2));
    }

    @Test
    void aFlowThatClosesALoopIsNotNeeded() {
        int[] branch1 = {0, 1, 2};
        int[] branch2 = {1, 2, 0};

        ObservableIslands tree = angles(3, branch1, branch2, at(3, 0, 1), at(3));
        assertArrayEquals(new boolean[] {true, true, false}, tree.getNeeded(0).flow());

        ObservableIslands loop = angles(3, branch1, branch2, at(3, 0, 1, 2), at(3));
        assertArrayEquals(new boolean[3], loop.getNeeded(0).flow());
    }

    @Test
    void magnitudesNeedALevelToBeCountedFrom() {
        int[] branch1 = {0, 1};
        int[] branch2 = {1, 2};
        ObservableIslands.Quantities floating = new ObservableIslands.Quantities(at(2, 0, 1), at(3), at(3));
        ObservableIslands.Quantities levelled = new ObservableIslands.Quantities(at(2, 0, 1), at(3), at(3, 1));

        ObservableIslands without = new ObservableIslands(3, branch1, branch2, List.of(floating));
        assertArrayEquals(new boolean[3], without.getObservable());
        assertArrayEquals(new boolean[2], without.getUnobservableBranch(), "the differences are known all the same");

        ObservableIslands with = new ObservableIslands(3, branch1, branch2, List.of(levelled));
        assertArrayEquals(new boolean[] {true, true, true}, with.getObservable());
        assertArrayEquals(new boolean[] {false, true, false}, with.getNeeded(0).level(), "the only voltage reading cannot be spared");
    }

    @Test
    void anIslandHoldsOnlyWhereBothProblemsHold() {
        // 0 - 1 - 2: active flows on both branches, reactive flow on the first only, voltage at 0 and 2
        int[] branch1 = {0, 1};
        int[] branch2 = {1, 2};
        ObservableIslands islands = new ObservableIslands(3, branch1, branch2, List.of(
                new ObservableIslands.Quantities(at(2, 0, 1), at(3), null),
                new ObservableIslands.Quantities(at(2, 0), at(3), at(3, 0))));

        assertArrayEquals(new boolean[] {false, true}, islands.getUnobservableBranch());
        assertArrayEquals(new int[] {0, 0, 1}, islands.getIsland());
        assertArrayEquals(new boolean[] {true, true, false}, islands.getObservable());
    }

    /**
     * The same question answered with numbers: the null space of the linearized measurement model
     * with random branch parameters holds every state the quantities cannot tell apart. A branch is
     * observable where no such state moves its two ends apart.
     */
    @Test
    void agreesWithTheRankOfTheMeasurementModelOnRandomNetworks() {
        Random random = new Random(20261126);
        int split = 0;
        for (int trial = 0; trial < 3000; trial++) {
            int nodeCount = 2 + random.nextInt(9);
            int branchCount = 1 + random.nextInt(2 * nodeCount);
            int[] branch1 = new int[branchCount];
            int[] branch2 = new int[branchCount];
            for (int branch = 0; branch < branchCount; branch++) {
                branch1[branch] = random.nextInt(nodeCount);
                do {
                    branch2[branch] = random.nextInt(nodeCount);
                } while (branch2[branch] == branch1[branch]);
            }
            double flowShare = random.nextDouble();
            double injectionShare = random.nextDouble();
            boolean[] flow = new boolean[branchCount];
            boolean[] injection = new boolean[nodeCount];
            boolean[] level = trial % 2 == 0 ? null : new boolean[nodeCount];
            for (int branch = 0; branch < branchCount; branch++) {
                flow[branch] = random.nextDouble() < flowShare;
            }
            for (int node = 0; node < nodeCount; node++) {
                injection[node] = random.nextDouble() < injectionShare;
                if (level != null) {
                    level[node] = random.nextDouble() < 0.2;
                }
            }
            String network = "trial " + trial + ": branches " + Arrays.toString(branch1) + " to " + Arrays.toString(branch2)
                    + ", flows " + Arrays.toString(flow) + ", injections " + Arrays.toString(injection) + ", levels " + Arrays.toString(level);

            ObservableIslands islands = new ObservableIslands(nodeCount, branch1, branch2,
                    List.of(new ObservableIslands.Quantities(flow, injection, level)));
            boolean[] unobservable = new boolean[branchCount];
            ObservableIslands.Needed needed = new ObservableIslands.Needed(new boolean[branchCount], new boolean[nodeCount], new boolean[nodeCount]);
            boolean[] determined = numericallyObservable(nodeCount, branch1, branch2, flow, injection, level, unobservable, needed, random);

            assertArrayEquals(unobservable, islands.getUnobservableBranch(), network);
            assertArrayEquals(determined, islands.getObservable(), network);
            assertArrayEquals(needed.flow(), islands.getNeeded(0).flow(), "flows whose loss lowers the rank, " + network);
            assertArrayEquals(needed.injection(), islands.getNeeded(0).injection(), "injections whose loss lowers the rank, " + network);
            assertArrayEquals(needed.level(), islands.getNeeded(0).level(), "levels whose loss lowers the rank, " + network);
            split += Arrays.stream(islands.getIsland()).max().orElse(0) > 0 && !allTrue(unobservable) ? 1 : 0;
        }
        assertTrue(split > 300, "the trials must include networks that fall into islands of more than one bus, had " + split);
    }

    private static boolean allTrue(boolean[] flags) {
        for (boolean flag : flags) {
            if (!flag) {
                return false;
            }
        }
        return true;
    }

    private static boolean[] numericallyObservable(int nodeCount, int[] branch1, int[] branch2, boolean[] flow, boolean[] injection,
                                                   boolean[] level, boolean[] unobservable, ObservableIslands.Needed needed, Random random) {
        double[] susceptance = new double[branch1.length];
        for (int branch = 0; branch < susceptance.length; branch++) {
            susceptance[branch] = 0.5 + random.nextDouble();
        }
        List<double[]> nullSpace;
        List<double[]> rows;
        List<boolean[]> flagOfRow = new ArrayList<>();
        List<Integer> indexOfRow = new ArrayList<>();
        boolean lost;
        do {
            rows = new ArrayList<>();
            flagOfRow.clear();
            indexOfRow.clear();
            for (int branch = 0; branch < branch1.length; branch++) {
                if (flow[branch] && !unobservable[branch]) {
                    double[] row = new double[nodeCount];
                    row[branch1[branch]] += susceptance[branch];
                    row[branch2[branch]] -= susceptance[branch];
                    rows.add(row);
                    flagOfRow.add(needed.flow());
                    indexOfRow.add(branch);
                }
            }
            for (int node = 0; node < nodeCount; node++) {
                double[] row = new double[nodeCount];
                boolean relevant = injection[node];
                for (int branch = 0; branch < branch1.length; branch++) {
                    if (branch1[branch] == node || branch2[branch] == node) {
                        relevant &= !unobservable[branch];
                        int other = branch1[branch] == node ? branch2[branch] : branch1[branch];
                        row[node] += susceptance[branch];
                        row[other] -= susceptance[branch];
                    }
                }
                if (relevant) {
                    rows.add(row);
                    flagOfRow.add(needed.injection());
                    indexOfRow.add(node);
                }
                if (level != null && level[node]) {
                    double[] reading = new double[nodeCount];
                    reading[node] = 1;
                    rows.add(reading);
                    flagOfRow.add(needed.level());
                    indexOfRow.add(node);
                }
            }
            nullSpace = nullSpace(rows, nodeCount);
            lost = false;
            for (int branch = 0; branch < branch1.length; branch++) {
                for (double[] state : nullSpace) {
                    if (!unobservable[branch] && Math.abs(state[branch1[branch]] - state[branch2[branch]]) > ZERO) {
                        unobservable[branch] = true;
                        lost = true;
                    }
                }
            }
        } while (lost);
        for (int row = 0; row < rows.size(); row++) {
            List<double[]> without = new ArrayList<>(rows);
            without.remove(row);
            flagOfRow.get(row)[indexOfRow.get(row)] = nullSpace(without, nodeCount).size() > nullSpace.size();
        }
        boolean[] determined = new boolean[nodeCount];
        Arrays.fill(determined, true);
        if (level != null) {
            for (double[] state : nullSpace) {
                for (int node = 0; node < nodeCount; node++) {
                    determined[node] &= Math.abs(state[node]) < ZERO;
                }
            }
        }
        return determined;
    }

    /** A basis of the states every row maps to zero, by elimination with full pivoting on the rows. */
    private static List<double[]> nullSpace(List<double[]> rows, int columnCount) {
        double[][] matrix = rows.stream().map(double[]::clone).toArray(double[][]::new);
        int[] pivotRowOfColumn = new int[columnCount];
        Arrays.fill(pivotRowOfColumn, -1);
        int rank = 0;
        for (int column = 0; column < columnCount && rank < matrix.length; column++) {
            int best = rank;
            for (int row = rank + 1; row < matrix.length; row++) {
                if (Math.abs(matrix[row][column]) > Math.abs(matrix[best][column])) {
                    best = row;
                }
            }
            if (Math.abs(matrix[best][column]) < ZERO) {
                continue;
            }
            double[] swap = matrix[rank];
            matrix[rank] = matrix[best];
            matrix[best] = swap;
            double pivot = matrix[rank][column];
            for (int c = 0; c < columnCount; c++) {
                matrix[rank][c] /= pivot;
            }
            for (int row = 0; row < matrix.length; row++) {
                double factor = matrix[row][column];
                if (row != rank && factor != 0) {
                    for (int c = 0; c < columnCount; c++) {
                        matrix[row][c] -= factor * matrix[rank][c];
                    }
                }
            }
            pivotRowOfColumn[column] = rank++;
        }
        List<double[]> basis = new ArrayList<>();
        for (int free = 0; free < columnCount; free++) {
            if (pivotRowOfColumn[free] >= 0) {
                continue;
            }
            double[] state = new double[columnCount];
            state[free] = 1;
            for (int column = 0; column < columnCount; column++) {
                if (pivotRowOfColumn[column] >= 0) {
                    state[column] = -matrix[pivotRowOfColumn[column]][free];
                }
            }
            basis.add(state);
        }
        assertEquals(columnCount - rank, basis.size());
        return basis;
    }
}
