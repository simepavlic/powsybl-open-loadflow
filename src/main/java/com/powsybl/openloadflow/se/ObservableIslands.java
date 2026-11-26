/**
 * Copyright (c) 2026, Elia Group (https://www.eliagroup.eu)
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/.
 * SPDX-License-Identifier: MPL-2.0
 */
package com.powsybl.openloadflow.se;

import gnu.trove.list.array.TIntArrayList;

import java.util.Arrays;
import java.util.List;

/**
 * Splits a network into the islands whose state its measured quantities determine, from where the
 * quantities are measured and not from what they read.
 *
 * <p>The active and the reactive quantities are looked at apart, as two decoupled problems of the
 * same shape. A flow relates the two ends of its branch and an injection the bus to all of its
 * neighbors. An island is observable in one problem when a tree of its branches can be vouched
 * for by distinct quantities, which {@link MeasurementForest} finds. The reactive problem also
 * needs a level to count magnitudes from, so a voltage reading ties its bus to a ground node, and
 * only a tree holding that node is determined.</p>
 *
 * <p>A branch between two trees is unobservable, and an injection at either of its ends says
 * nothing about one island alone, so it is left out and the forests are grown again. That repeats
 * until no branch is lost, which leaves every island observable from the quantities inside it.</p>
 *
 * @author Šime Pavlić {@literal <sime.pavlic at kickstage.com>}
 */
final class ObservableIslands {

    /**
     * The quantities of one decoupled problem.
     *
     * @param flow      per branch, whether its flow is measured
     * @param injection per node, whether its injection is measured
     * @param level     per node, whether a reading fixes its level; null where the problem has no
     *                  level to fix, as with angles, which are counted from a reference
     */
    record Quantities(boolean[] flow, boolean[] injection, boolean[] level) {
    }

    /** What one problem needs: per branch and per node, whether its forest would shrink without the quantity. */
    record Needed(boolean[] flow, boolean[] injection, boolean[] level) {
    }

    private final int nodeCount;

    private final int[] branch1;

    private final int[] branch2;

    private final List<Quantities> problems;

    private final TIntArrayList[] branchesAt;

    private final boolean[] unobservableBranch;

    private final int[] island;

    private final boolean[] observable;

    private final Forest[] forests;

    private final Needed[] needed;

    /**
     * @param nodeCount the number of nodes
     * @param branch1   one end of each branch
     * @param branch2   its other end
     * @param problems  the measured quantities of each decoupled problem
     */
    ObservableIslands(int nodeCount, int[] branch1, int[] branch2, List<Quantities> problems) {
        this.nodeCount = nodeCount;
        this.branch1 = branch1;
        this.branch2 = branch2;
        this.problems = problems;
        branchesAt = new TIntArrayList[nodeCount];
        for (int node = 0; node < nodeCount; node++) {
            branchesAt[node] = new TIntArrayList(4);
        }
        for (int branch = 0; branch < branch1.length; branch++) {
            if (branch1[branch] != branch2[branch]) {
                branchesAt[branch1[branch]].add(branch);
                branchesAt[branch2[branch]].add(branch);
            }
        }
        unobservableBranch = new boolean[branch1.length];
        observable = new boolean[nodeCount];
        forests = new Forest[problems.size()];
        needed = new Needed[problems.size()];
        island = split();
    }

    private int[] split() {
        boolean lost = true;
        while (lost) {
            lost = false;
            for (int p = 0; p < forests.length; p++) {
                forests[p] = new Forest(problems.get(p));
                int[] tree = forests[p].forest.trees();
                for (int branch = 0; branch < branch1.length; branch++) {
                    if (!unobservableBranch[branch] && tree[branch1[branch]] != tree[branch2[branch]]) {
                        unobservableBranch[branch] = true;
                        lost = true;
                    }
                }
            }
        }

        Arrays.fill(observable, true);
        for (int p = 0; p < forests.length; p++) {
            int[] tree = forests[p].forest.trees();
            if (problems.get(p).level() != null) {
                for (int node = 0; node < nodeCount; node++) {
                    observable[node] &= tree[node] == tree[nodeCount];
                }
            }
        }

        int[] root = new int[nodeCount];
        Arrays.setAll(root, node -> node);
        for (int branch = 0; branch < branch1.length; branch++) {
            if (!unobservableBranch[branch]) {
                root[MeasurementForest.root(root, branch1[branch])] = MeasurementForest.root(root, branch2[branch]);
            }
        }
        int[] number = new int[nodeCount];
        Arrays.fill(number, -1);
        int[] islandOf = new int[nodeCount];
        int count = 0;
        for (int node = 0; node < nodeCount; node++) {
            int r = MeasurementForest.root(root, node);
            if (number[r] < 0) {
                number[r] = count++;
            }
            islandOf[node] = number[r];
        }
        return islandOf;
    }

    /** An injection counts only where every branch at its bus stays inside one island. */
    boolean isInjectionRelevant(int node) {
        TIntArrayList at = branchesAt[node];
        for (int i = 0; i < at.size(); i++) {
            if (unobservableBranch[at.getQuick(i)]) {
                return false;
            }
        }
        return true;
    }

    /** The island of each node, numbered from 0 in the order of their first node. */
    int[] getIsland() {
        return island;
    }

    /** Per node, whether every problem determines it. */
    boolean[] getObservable() {
        return observable;
    }

    /** Per branch, whether its two ends lie in different islands. */
    boolean[] getUnobservableBranch() {
        return unobservableBranch;
    }

    /**
     * Per problem, the quantities its forest would shrink without. Worked out when first asked,
     * since it costs one search per quantity and an estimation does not need it.
     */
    Needed getNeeded(int problem) {
        if (needed[problem] == null) {
            needed[problem] = forests[problem].needed();
        }
        return needed[problem];
    }

    /** The forest of one problem over the branches still observable, and which quantity each candidate stands for. */
    private final class Forest {

        private final MeasurementForest forest;

        private final int[] flowQuantity = new int[branch1.length];

        private final int[] injectionQuantity = new int[nodeCount];

        private final int[] levelQuantity = new int[nodeCount];

        private Forest(Quantities quantities) {
            Arrays.fill(flowQuantity, -1);
            Arrays.fill(injectionQuantity, -1);
            Arrays.fill(levelQuantity, -1);
            TIntArrayList end1 = new TIntArrayList();
            TIntArrayList end2 = new TIntArrayList();
            TIntArrayList quantity = new TIntArrayList();
            int count = 0;
            // flows and levels first: each can only go to its own branch, so taking them greedily loses nothing
            for (int branch = 0; branch < branch1.length; branch++) {
                if (quantities.flow()[branch] && !unobservableBranch[branch] && branch1[branch] != branch2[branch]) {
                    flowQuantity[branch] = count++;
                    end1.add(branch1[branch]);
                    end2.add(branch2[branch]);
                    quantity.add(flowQuantity[branch]);
                }
            }
            boolean withLevel = quantities.level() != null;
            for (int node = 0; withLevel && node < nodeCount; node++) {
                if (quantities.level()[node]) {
                    levelQuantity[node] = count++;
                    end1.add(node);
                    end2.add(nodeCount); // the ground node
                    quantity.add(levelQuantity[node]);
                }
            }
            for (int node = 0; node < nodeCount; node++) {
                if (quantities.injection()[node] && isInjectionRelevant(node)) {
                    injectionQuantity[node] = count++;
                    TIntArrayList at = branchesAt[node];
                    for (int i = 0; i < at.size(); i++) {
                        int branch = at.getQuick(i);
                        end1.add(branch1[branch]);
                        end2.add(branch2[branch]);
                        quantity.add(injectionQuantity[node]);
                    }
                }
            }
            forest = new MeasurementForest(nodeCount + (withLevel ? 1 : 0), end1.toArray(), end2.toArray(), quantity.toArray(), count);
        }

        private Needed needed() {
            boolean[] flow = new boolean[branch1.length];
            boolean[] injection = new boolean[nodeCount];
            boolean[] level = new boolean[nodeCount];
            for (int branch = 0; branch < flow.length; branch++) {
                flow[branch] = flowQuantity[branch] >= 0 && forest.needs(flowQuantity[branch]);
            }
            for (int node = 0; node < nodeCount; node++) {
                injection[node] = injectionQuantity[node] >= 0 && forest.needs(injectionQuantity[node]);
                level[node] = levelQuantity[node] >= 0 && forest.needs(levelQuantity[node]);
            }
            return new Needed(flow, injection, level);
        }
    }
}
