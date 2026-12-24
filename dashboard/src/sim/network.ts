// The network that steers the robot, run without a machine learning library

// Layer whose numbers are 32 bit floats in base64, lowest byte first
interface PackedLayer {
  weights: string
  bias: string
}

export interface PackedNetwork {
  // Taken from each input, which is then multiplied with scale
  mean: string
  scale: string
  // Networks whose answers are averaged, each with the same layers
  members: PackedLayer[][]
}

type Network = (inputs: number[]) => number[]

function unpack(text: string): Float32Array {
  const bytes = Uint8Array.from(atob(text), (c) => c.charCodeAt(0))
  const view = new DataView(bytes.buffer)
  return Float32Array.from({ length: bytes.length / 4 }, (_, i) => view.getFloat32(4 * i, true))
}

// numbers going in, and one row of weights for each number that comes out -> what comes out
function runLayer(inputs: Float32Array, weights: Float32Array, bias: Float32Array): Float32Array {
  const outputs = bias.slice()
  for (let row = 0; row < bias.length; row++) {
    let sum = bias[row] as number
    const start = row * inputs.length
    for (let i = 0; i < inputs.length; i++) {
      sum += (weights[start + i] as number) * (inputs[i] as number)
    }
    outputs[row] = sum
  }
  return outputs
}

// -> function that gives the answer to a list of inputs
// Raises an Error if the sizes of the layers do not fit together
export function unpackNetwork(packed: PackedNetwork): Network {
  const [mean, scale] = [unpack(packed.mean), unpack(packed.scale)]
  const members = packed.members.map((layers) =>
    layers.map(({ weights, bias }) => ({ weights: unpack(weights), bias: unpack(bias) })),
  )
  for (const layers of members) {
    let size = mean.length
    for (const { weights, bias } of layers) {
      if (weights.length !== size * bias.length) throw new Error('The network is broken')
      size = bias.length
    }
  }
  return (inputs) => {
    const level = mean.map((middle, i) => ((inputs[i] as number) - middle) * (scale[i] as number))
    const answers = members.map((layers) =>
      layers.reduce<Float32Array>((values, { weights, bias }, i) => {
        const outputs = runLayer(values, weights, bias)
        return i < layers.length - 1 ? outputs.map(Math.tanh) : outputs
      }, level),
    )
    const sums = answers.reduce((a, b) => a.map((value, i) => value + (b[i] as number)))
    return Array.from(sums, (sum) => sum / members.length)
  }
}
