export type Image = SrfViz.Messages[17];
export type Cloud = SrfViz.Messages[21];

/** what the app may name otherwise: the status, the two nodes and the topics */
export interface RealSenseNames { status: string; camera: string; processor: string; color: string; depth: string; process: string; points: string }

export type RealSenseHost = {
  subscribe(name: 'diagnostics', callback: (message: SrfViz.Messages[10]) => void): () => void;
  subscribe(name: `${string}/pose`, callback: (message: SrfViz.Messages[2]) => void): () => void;
  subscribe(name: string, callback: (cloud: Cloud, origin: string) => void, options: { kind: 21; qos: string; allOrigins: true }): () => void;
  subscribe(name: string, callback: (image: Image, origin: string) => void, options: { allOrigins: true }): () => void;
  latest(name: string): Cloud | undefined;
  callService(name: 'params/set', request: { node: string; parameters: Record<string, unknown> }): Promise<{ results?: SrfViz.ParameterResult[] }>;
} & SrfViz.Host;
