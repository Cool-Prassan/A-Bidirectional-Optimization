let cols, rows; // Number of columns and rows in the maze grid
let w = 15; // Cell size
let maze = [];
let path = [];
let path2 = [];

let knownGridAStar;
let knownGridAStar2;

function setup() {
  createCanvas(1800, 900);
  cols = floor(width / w);
  rows = floor(height / w);

  noiseSeed(floor(random(1000))); // Random map each time
  for (let j = 0; j < rows; j++) {
    let row = [];
    for (let i = 0; i < cols; i++) {
      row.push(new Cell(i, j));
    }
    maze.push(row);
  }

  generateTerrain();

  knownGridAStar = createKnownGrid();
  knownGridAStar2 = createKnownGrid();

  const startA = knownGridAStar[1][1];
  const goalA  = knownGridAStar[rows - 2][cols - 2];

  const startB = knownGridAStar2[1][1];
  const goalB  = knownGridAStar2[rows - 2][cols - 2];

  revealNodeFromMaze(startA);
  revealNodeFromMaze(goalA);
  revealNodeFromMaze(startB);
  revealNodeFromMaze(goalB);

  resetNodes(knownGridAStar);
  path = aStar(knownGridAStar, startA, goalA);
  let cost1 = getPathCost(path, knownGridAStar);
  console.log("Total cost (aStar):", cost1);

  resetNodes(knownGridAStar2);
  path2 = aStar2(knownGridAStar2, startB, goalB);
  let cost2 = getPathCost(path2, knownGridAStar2);
  console.log("Total cost (aStar2):", cost2);
}

function draw() {
  background(240);
  for (let row of maze) {
    for (let cell of row) {
      cell.show();
    }
  }

  if (path2.length > 0) {
    stroke(255, 0, 0); // Red line
    strokeWeight(3);
    noFill();

    beginShape();
    for (let [x, y] of path2) {
      vertex(x * w + w / 2, y * w + w / 2);
    }
    endShape();
  }

  if (path.length > 0) {
    stroke(0, 0, 255); // Blue line
    strokeWeight(4);
    noFill();

    beginShape();
    for (let [x, y] of path) {
      vertex(x * w + w / 2, y * w + w / 2); // center of each cell
    }
    endShape();
  }
}

function generateTerrain() {
  for (let j = 0; j < rows; j++) {
    for (let i = 0; i < cols; i++) {
      let cell = maze[j][i];

      // Layered Perlin noise
      let n1 = noise(i * 0.1, j * 0.1);
      let n2 = noise(i * 0.2 + 100, j * 0.2 + 100);
      let combined = (n1 + n2) / 2;

      // Walls (terrain types)
      if (combined < 0.35) {
        cell.wall = true;
      } else if (combined < 0.45) {
        cell.cost = 5;
      } else if (combined < 0.55) {
        cell.cost = 3;
      }

      // Add occasional random obstacles
      if (random() < 0.02 && !cell.wall) {
        cell.wall = true;
      }
    }
  }

  // Force Start and Goal positions to be clear
  maze[1][1].wall = false;
  maze[rows - 2][cols - 2].wall = false;
  maze[1][1].start = true;
  maze[rows - 2][cols - 2].goal = true; 
}

class Cell {
  constructor(i, j) {
    this.i = i;
    this.j = j;
    this.wall = false;
    this.cost = 1;
    this.start = false;
    this.goal = false;
  }

  show() {
    let x = this.i * w;
    let y = this.j * w;

    if (this.wall) {
      fill(0);
    } else if (this.cost === 5) {
      fill(80);
    } else if (this.cost === 3) {
      fill(150);
    } else {
      fill(255);
    }

    stroke(200);
    rect(x, y, w, w);

    if (this.start) {
      fill(0, 255, 0);
      rect(x + 6, y + 6, w - 12, w - 12);
    }

    if (this.goal) {
      fill(255, 0, 0);
      rect(x + 6, y + 6, w - 12, w - 12);
    }
  }
}

//A*

class Node {
  constructor(x, y, isWall = false, cost) {
    //universeal constructor 
    this.x = x;
    this.y = y;
    this.isWall = isWall;
    this.cost = cost;
    //For aStar()
    this.g = Infinity;
    this.h = 0;
    this.f = Infinity;
    this.parent = null;
    //For aStar2()
    this.gStart = Infinity;  
    this.hStart = 0;  
    this.fStart = Infinity;  
    this.parentStart = null;
    //For aStar2()
    this.gGoal  = Infinity;  
    this.hGoal  = 0;  
    this.fGoal  = Infinity;  
    this.parentGoal  = null;
    //Flags
    this.visitedStart = false;
    this.visitedGoal = false;
  }
}

function createKnownGrid() {
  let grid = [];
  for (let y = 0; y < rows; y++) {
    grid[y] = [];
    for (let x = 0; x < cols; x++) {
      grid[y][x] = new Node(x, y, false, 1);
      grid[y][x].unknown = true; 
    }
  }
  return grid;
}

function revealNodeFromMaze(node) {
  const real = maze[node.y][node.x];
  node.isWall = real.wall;
  node.cost = real.cost;
  node.unknown = false;
}

function heuristic(a, b) {
  // Euclidean distance
  return Math.sqrt((a.x - b.x) ** 2 + (a.y - b.y) ** 2);
}

function getNeighbors(grid, node) {
  const neighbors = [];
  const { x, y } = node;
  const directions = [[0,-1],[1,0],[0,1],[-1,0]];
  for (const [dx, dy] of directions) {
    const nx = x + dx;
    const ny = y + dy;
    if (ny >= 0 && ny < grid.length && nx >= 0 && nx < grid[0].length) {
      neighbors.push(grid[ny][nx]); // don’t filter by isWall yet
    }
  }
  return neighbors;
}

function resetNodes(grid) {
  for (const row of grid) {
    for (const n of row) {
      // reset single-source A*
      n.g = Infinity; n.h = 0; n.f = Infinity; n.parent = null;
      // reset bidirectional A*
      n.gStart = Infinity; n.hStart = 0; n.fStart = Infinity; n.parentStart = null;
      n.gGoal  = Infinity; n.hGoal  = 0; n.fGoal  = Infinity; n.parentGoal  = null;

      n.visitedStart = false;
      n.visitedGoal = false;
    }
  }
}

function aStar(grid, start, end) {


  const startTime = performance.now(); // Start timing

  const openSet = [];
  start.g = 0;
  start.h = heuristic(start, end);
  start.f = start.h;
  openSet.push(start);

  while (openSet.length > 0) {
    // Get node with lowest f
    let current = openSet.reduce((lowest, node) =>
      node.f < lowest.f ? node : lowest
    );

    if (current === end) {
      // Path found
      const endTime = performance.now(); // End timing
      console.log(`A* search took ${(endTime - startTime).toFixed(2)} ms`);

      const path = [];
      let temp = current;
        while (temp) {
          path.push([temp.x, temp.y]);
          temp = temp.parent;
        }
      return path.reverse();
    }

    // Remove current from openSet
    openSet.splice(openSet.indexOf(current), 1);

    for (const neighbor of getNeighbors(grid, current)) {
      // REVEAL upon first sight
      if (neighbor.unknown) revealNodeFromMaze(neighbor);
      if (neighbor.isWall) continue; // only now we can reject

      const tentativeG = current.g + (neighbor.cost ?? 1);
      if (tentativeG < neighbor.g) {
        neighbor.parent = current;
        neighbor.g = tentativeG;
        neighbor.h = heuristic(neighbor, end);
        neighbor.f = neighbor.g + neighbor.h;

        if (!openSet.includes(neighbor)) {
          openSet.push(neighbor);
        }
      }
    }
  }
  const endTime = performance.now();
  console.log(`A* search failed. Time elapsed: ${(endTime - startTime).toFixed(2)} ms`);
  return [];
}

function aStar2(grid, start, end) {

  const startTime = performance.now();

  const H = grid.length;
  const W = grid[0].length;
  const N = H * W;
  const idx = (x, y) => y * W + x; // index helper

  // Typed arrays for the hot numeric state (lazy, compact, fast to read/write)
  const gStart = new Float32Array(N);
  const hStart = new Float32Array(N);
  const fStart = new Float32Array(N);
  const gGoal  = new Float32Array(N);
  const hGoal  = new Float32Array(N);
  const fGoal  = new Float32Array(N);

  // init to +Infinity so comparisons work (Float32Array accepts Infinity)
  for (let i = 0; i < N; i++) {
    gStart[i] = Infinity; fStart[i] = Infinity; hStart[i] = 0;
    gGoal[i]  = Infinity; fGoal[i]  = Infinity; hGoal[i]  = 0;
  }

  // small sorted-insert helper that uses the corresponding f-array
  function insertSorted(arr, node, fArr) {
    const keyI = idx(node.x, node.y);
    const key = fArr[keyI];
    let lo = 0, hi = arr.length;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      const midNode = arr[mid];
      const midVal = fArr[idx(midNode.x, midNode.y)];
      if (midVal < key) lo = mid + 1;
      else hi = mid;
    }
    arr.splice(lo, 0, node);
  }

  const openS = [];
  const openG = [];

  // init start/goal indices & typed-array values
  const startI = idx(start.x, start.y);
  const goalI  = idx(end.x, end.y);

  gStart[startI] = 0;
  hStart[startI] = heuristic(start, end);
  fStart[startI] = gStart[startI] + hStart[startI];
  start.visitedStart = true;
  insertSorted(openS, start, fStart);

  gGoal[goalI] = 0;
  hGoal[goalI] = heuristic(end, start);
  fGoal[goalI] = gGoal[goalI] + hGoal[goalI];
  end.visitedGoal = true;
  insertSorted(openG, end, fGoal);

  let bestPath = null;
  let bestCost = Infinity;

  let nodesExpandedStart = 0;
  let nodesExpandedGoal  = 0;

  const dirs = [[0,-1],[1,0],[0,1],[-1,0]];

  while (openS.length > 0 && openG.length > 0) {
    // --- start-side expansion ---
    const currentStart = openS.shift();
    nodesExpandedStart++;

    if (!currentStart) break;
    if (currentStart.visitedGoal) {
      const endTime = performance.now();
      console.log(`Bidirectional A* search took ${(endTime - startTime).toFixed(2)} ms`);
      console.log("Nodes expanded (start):", nodesExpandedStart, " (goal):", nodesExpandedGoal);
      return reconstructPathBidirectional(currentStart, true);
    }

    // neighbors
    for (const nb of getNeighbors(grid, currentStart)) {
      if (nb.unknown) revealNodeFromMaze(nb);
      if (nb.isWall) continue;

      const curI = idx(currentStart.x, currentStart.y);
      const nbI  = idx(nb.x, nb.y);

      const tentative = gStart[curI] + (nb.cost ?? 1);
      if (tentative < gStart[nbI]) {
        // update typed-array numeric state
        gStart[nbI] = tentative;
        hStart[nbI] = heuristic(nb, end);
        fStart[nbI] = gStart[nbI] + hStart[nbI];

        // still keep node.parentStart for reconstruction (no change to your existing code)
        nb.parentStart = currentStart;

        if (!nb.visitedStart) {
          nb.visitedStart = true;
          insertSorted(openS, nb, fStart);
        }
      }

      if (nb.visitedGoal) {
        const candidate = reconstructPathBidirectional(nb, true);
        const cost = getPathCost(candidate, grid);
        if (cost < bestCost) {
          bestCost = cost;
          bestPath = candidate;
        }
      }
    }

    // --- goal-side expansion ---
    const currentGoal = openG.shift();
    nodesExpandedGoal++;

    if (!currentGoal) break;
    if (currentGoal.visitedStart) {
      const endTime = performance.now();
      console.log(`Bidirectional A* search took ${(endTime - startTime).toFixed(2)} ms`);
      console.log("Nodes expanded (start):", nodesExpandedStart, " (goal):", nodesExpandedGoal);
      return reconstructPathBidirectional(currentGoal, false);
    }

    for (const nb of getNeighbors(grid, currentGoal)) {
      if (nb.unknown) revealNodeFromMaze(nb);
      if (nb.isWall) continue;

      const curI = idx(currentGoal.x, currentGoal.y);
      const nbI  = idx(nb.x, nb.y);

      const tentative = gGoal[curI] + (nb.cost ?? 1);
      if (tentative < gGoal[nbI]) {
        gGoal[nbI] = tentative;
        hGoal[nbI] = heuristic(nb, start);
        fGoal[nbI] = gGoal[nbI] + hGoal[nbI];

        nb.parentGoal = currentGoal;

        if (!nb.visitedGoal) {
          nb.visitedGoal = true;
          insertSorted(openG, nb, fGoal);
        }
      }

      if (nb.visitedStart) {
        const candidate = reconstructPathBidirectional(nb, false);
        const cost = getPathCost(candidate, grid);
        if (cost < bestCost) {
          bestCost = cost;
          bestPath = candidate;
        }
      }
    }

    // termination: compare bestCost to fronts (now using typed arrays)
    if (bestCost < Infinity) {
      const minFStart = openS.length > 0 ? fStart[idx(openS[0].x, openS[0].y)] : Infinity;
      const minFGoal  = openG.length > 0 ? fGoal[idx(openG[0].x, openG[0].y)]  : Infinity;

      if (bestCost <= minFStart + minFGoal) {
        const endTime = performance.now();
        console.log(`Bidirectional A* search took ${(endTime - startTime).toFixed(2)} ms`);
        console.log("Nodes expanded (start):", nodesExpandedStart, " (goal):", nodesExpandedGoal);
        return bestPath || [];
      }
    }
  }

  const endTime = performance.now();
  console.log(`Bidirectional A* search took ${(endTime - startTime).toFixed(2)} ms`);
  console.log("Nodes expanded (start):", nodesExpandedStart, " (goal):", nodesExpandedGoal);
  return bestPath || [];
}

function heuristicToFrontier(node, frontier) {
  if (!frontier || frontier.length === 0) return heuristic(node, node);
  let best = Infinity;
  for (const other of frontier) {
    const h = heuristic(node, other);
    if (h < best) best = h;
  }
  return (best === Infinity) ? 0 : best;
}

function reconstructPathBidirectional(meetingNode, fromStartSide) {
  const pathStart = [];
  let temp = meetingNode;
  while (temp) {
    pathStart.push([temp.x, temp.y]);
    temp = temp.parentStart;
  }
  pathStart.reverse();

  const pathGoal = [];
  temp = meetingNode.parentGoal; // skip meeting node once
  while (temp) {
    pathGoal.push([temp.x, temp.y]);
    temp = temp.parentGoal;
  }
  return [...pathStart, ...pathGoal];
}

function getPathCost(path, grid) {
  let cost = 0;
  for (let i = 1; i < path.length; i++) {
    const [x, y] = path[i];
    cost += grid[y][x].cost;
  }
  return cost;
}