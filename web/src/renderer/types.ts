export interface RectNm {
  readonly minX: number;
  readonly minY: number;
  readonly maxX: number;
  readonly maxY: number;
}

export interface LayerMeta {
  readonly id: number;
  readonly name: string;
  readonly role: string;
  readonly color: string;
}

export interface IndexRange {
  readonly indexOffset: number;
  readonly indexCount: number;
}

export interface LayerIndexRange {
  readonly layerId: number;
  readonly indexOffset: number;
  readonly indexCount: number;
}

export interface InstanceRange {
  readonly offset: number;
  readonly count: number;
}

export interface LayerInstanceRange {
  readonly layerId: number;
  readonly offset: number;
  readonly count: number;
}

export interface MultiLayerInstanceRange {
  readonly layerIds: readonly number[];
  readonly offset: number;
  readonly count: number;
}

export interface StaticBoardScene {
  readonly boardName: string;
  readonly originNm: readonly [number, number];
  readonly outlineNm: RectNm;
  readonly layers: readonly LayerMeta[];
  readonly polyVertices: Float32Array;
  readonly polyIndices: Uint32Array;
  readonly substrate: IndexRange;
  readonly cutouts: IndexRange;
  readonly keepoutFills: IndexRange;
  readonly sdfInstances: Float32Array;
  readonly outlineStrokes: InstanceRange;
  readonly cutoutStrokes: InstanceRange;
  readonly keepoutStrokes: InstanceRange;
  readonly smdPadsByLayer: readonly LayerInstanceRange[];
  readonly thtPads: InstanceRange;
  readonly multiLayerPads: readonly MultiLayerInstanceRange[];
  readonly padDrills: InstanceRange;
}

export interface PourMeshData {
  readonly vertices: Float32Array;
  readonly indices: Uint32Array;
  readonly ranges: readonly LayerIndexRange[];
}

export interface DynamicFrameScene {
  readonly frameIndex: number;
  readonly pourRevision: number;
  readonly tracksBuffer: Float32Array;
  readonly trackRanges: readonly LayerInstanceRange[];
  readonly viasBuffer: Float32Array;
  readonly outerRange: InstanceRange;
  readonly drillRange: InstanceRange;
  /**
   * Tri-state pour payload:
   * - `undefined`: unchanged since previous `pourRevision` (keep cached GPU pour buffers)
   * - `null`: pours cleared / empty (drop cached GPU pour buffers)
   * - `PourMeshData`: newly triangulated pours to upload
   */
  readonly pours: PourMeshData | null | undefined;
}

export interface LayerVisibility {
  readonly layers: Readonly<Record<number, boolean>>;
  readonly outline: boolean;
  readonly pads: boolean;
  readonly vias: boolean;
  readonly keepouts: boolean;
  readonly pours: boolean;
}

export interface CameraState {
  readonly panXNm: number;
  readonly panYNm: number;
  readonly zoomPxPerNm: number;
}

export interface BoardRenderer {
  setStaticBoard(scene: StaticBoardScene | null): void;
  setFrame(frame: DynamicFrameScene | null): void;
  setVisibility(visibility: LayerVisibility): void;
  setCamera(camera: CameraState): void;
  resize(cssWidth: number, cssHeight: number, dpr: number): void;
  render(): void;
  dispose(): void;
}

export function createDefaultVisibility(layers: readonly LayerMeta[]): LayerVisibility {
  const layerMap: Record<number, boolean> = {};
  for (const layer of layers) {
    layerMap[layer.id] = true;
  }
  return {
    layers: layerMap,
    outline: true,
    pads: true,
    vias: true,
    keepouts: true,
    pours: true,
  };
}
