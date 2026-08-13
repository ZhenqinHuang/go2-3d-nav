import * as THREE from 'three';
import { BaseLayer } from './BaseLayer';
import type { LayerConfig } from '../../types/LayerConfig';
import type { RosbridgeConnection } from '../../utils/RosbridgeConnection';

export class GridLayer extends BaseLayer {
  private grid: THREE.GridHelper;

  constructor(scene: THREE.Scene, config: LayerConfig, connection: RosbridgeConnection | null = null) {
    super(scene, config, connection);
    this.grid = new THREE.GridHelper(20, 20, 0x334155, 0x1e293b);
    this.grid.rotation.x = Math.PI / 2;
    this.grid.position.z = -0.01;
    this.object3D = this.grid;
    scene.add(this.grid);
  }

  getMessageType(): null { return null; }
  update(): void {}

  dispose(): void {
    this.scene.remove(this.grid);
    this.grid.dispose();
    super.dispose();
  }
}
