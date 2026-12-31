export type Image = SrfViz.Messages[17];
export type Cloud = SrfViz.Messages[21];

/** what the app may name otherwise: the status, the two nodes and the topics */
export interface RealSenseNames { status: string; camera: string; processor: string; color: string; depth: string; process: string; points: string }

export type RealSenseHost = {
  onTopic(name: 'diagnostics', callback: (message: SrfViz.Messages[10]) => void): () => void;
  onTopic(name: `${string}/pose`, callback: (message: SrfViz.Messages[2]) => void): () => void;
  onTopic(name: string, callback: (cloud: Cloud, origin: string) => void, options: { kind: 21; qos: string; allOrigins: true }): () => void;
  onTopic(name: string, callback: (image: Image, origin: string) => void, options: { allOrigins: true }): () => void;
  latest(name: string): Cloud | undefined;
  rpc(method: 'params/set', params: { node: string; parameters: Record<string, unknown> }): Promise<{ results?: SrfViz.ParameterResult[] }>;
} & SrfViz.Host;
