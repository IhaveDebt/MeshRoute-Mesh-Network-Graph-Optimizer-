//
// MeshRoute.swift
// Simulated mesh network graph with multi-metric routing optimizer (Dijkstra + multi-criteria heuristics)
// Swift 5+
//

import Foundation

struct Node: Hashable {
    let id: String
}

struct Edge {
    let from: Node
    let to: Node
    let latency: Double // ms
    let loss: Double    // probability [0,1]
    let bandwidth: Double // kbps
}

class MeshGraph {
    var nodes: Set<Node> = []
    var edges: [Node: [Edge]] = [:]
    
    func addNode(_ id: String) {
        let n = Node(id: id)
        nodes.insert(n)
        edges[n] = edges[n] ?? []
    }
    func addEdge(_ a: String, _ b: String, latency: Double, loss: Double, bandwidth: Double) {
        let na = Node(id: a); let nb = Node(id: b)
        nodes.insert(na); nodes.insert(nb)
        edges[na, default: []].append(Edge(from: na, to: nb, latency: latency, loss: loss, bandwidth: bandwidth))
        edges[nb, default: []].append(Edge(from: nb, to: na, latency: latency, loss: loss, bandwidth: bandwidth))
    }
    
    // Multi-criteria cost: combine normalized latency and loss and inverse bandwidth; weights adjustable
    func route(from: String, to: String, wLatency: Double = 0.6, wLoss: Double = 0.3, wBandwidth: Double = 0.1) -> ([String], Double)? {
        let start = Node(id: from); let target = Node(id: to)
        guard nodes.contains(start), nodes.contains(target) else { return nil }
        // normalize metrics by scanning all edges
        var maxLat: Double = 1; var maxLoss: Double = 1; var maxBw: Double = 1
        for (_, arr) in edges {
            for e in arr {
                maxLat = max(maxLat, e.latency)
                maxLoss = max(maxLoss, e.loss)
                maxBw = max(maxBw, e.bandwidth)
            }
        }
        // Dijkstra with custom cost
        var dist: [Node: Double] = [:]
        var prev: [Node: Node] = [:]
        var pq = PriorityQueue<Node>(ascending: true)
        for n in nodes { dist[n] = Double.infinity }
        dist[start] = 0
        pq.push(start, priority: 0)
        while let (u, _) = pq.pop() {
            if u == target { break }
            guard let neighbors = edges[u] else { continue }
            for e in neighbors {
                // normalized cost components
                let nLat = e.latency / maxLat
                let nLoss = e.loss / maxLoss
                let nInvBw = (maxBw - e.bandwidth) / maxBw
                let cost = wLatency * nLat + wLoss * nLoss + wBandwidth * nInvBw
                let alt = dist[u]! + cost
                if alt < dist[e.to]! {
                    dist[e.to] = alt
                    prev[e.to] = u
                    pq.push(e.to, priority: alt)
                }
            }
        }
        if dist[target] == Double.infinity { return nil }
        // reconstruct path
        var path: [String] = []
        var cur: Node? = target
        while cur != nil {
            path.append(cur!.id)
            cur = prev[cur!]
        }
        return (path.reversed(), dist[target]!)
    }
}

// Small binary heap priority queue
struct PriorityQueue<Element: Hashable> {
    private var heap: [(Element, Double)] = []
    private var indexMap: [Element:Int] = [:]
    let ascending: Bool
    init(ascending: Bool = true) { self.ascending = ascending }
    mutating func push(_ e: Element, priority: Double) {
        heap.append((e, priority))
        indexMap[e] = heap.count - 1
        siftUp(heap.count - 1)
    }
    mutating func pop() -> (Element, Double)? {
        if heap.isEmpty { return nil }
        let top = heap[0]
        heap[0] = heap[heap.count - 1]
        indexMap[heap[0].0] = 0
        heap.removeLast()
        indexMap.removeValue(forKey: top.0)
        siftDown(0)
        return top
    }
    private mutating func siftUp(_ i: Int) {
        var i = i
        while i > 0 {
            let p = (i - 1) / 2
            if compare(heap[i].1, heap[p].1) {
                heap.swapAt(i, p)
                indexMap[heap[i].0] = i
                indexMap[heap[p].0] = p
                i = p
            } else { break }
        }
    }
    private mutating func siftDown(_ i0: Int) {
        var i = i0
        while true {
            let l = i*2 + 1; let r = i*2 + 2
            var candidate = i
            if l < heap.count && compare(heap[l].1, heap[candidate].1) { candidate = l }
            if r < heap.count && compare(heap[r].1, heap[candidate].1) { candidate = r }
            if candidate == i { break }
            heap.swapAt(i, candidate)
            indexMap[heap[i].0] = i
            indexMap[heap[candidate].0] = candidate
            i = candidate
        }
    }
    private func compare(_ a: Double, _ b: Double) -> Bool {
        return ascending ? a < b : a > b
    }
}

// Demo
func demoMeshRoute() {
    print("=== MeshRoute Demo ===")
    let g = MeshGraph()
    // build small mesh
    g.addNode("A"); g.addNode("B"); g.addNode("C"); g.addNode("D"); g.addNode("E")
    g.addEdge("A","B", latency: 10, loss: 0.01, bandwidth: 500)
    g.addEdge("B","C", latency: 20, loss: 0.02, bandwidth: 800)
    g.addEdge("A","D", latency: 50, loss: 0.05, bandwidth: 200)
    g.addEdge("D","C", latency: 10, loss: 0.01, bandwidth: 1000)
    g.addEdge("C","E", latency: 15, loss: 0.01, bandwidth: 600)
    g.addEdge("B","E", latency: 80, loss: 0.2, bandwidth: 150)
    if let (path, cost) = g.route(from: "A", to: "E") {
        print("Best path A -> E:", path, "cost:", String(format: "%.4f", cost))
    } else {
        print("No path found")
    }
}

demoMeshRoute()
