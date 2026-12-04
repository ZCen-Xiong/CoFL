import json,struct
from pathlib import Path
import numpy as np
import pytest
from cofl.generation.mesh_band_raster import (StaticGLB,UnsupportedGeometry,node_transform,
    stage_asset_rotation,clip_height,mark_polygon,build_case_band,MeshBandRaster)
from cofl.generation.obstacle_scene import write_glb


def glb(path,document,binary):
    document=dict(document,asset={'version':'2.0'},buffers=[{'byteLength':len(binary)}])
    header=json.dumps(document).encode();header+=b' '*(-len(header)%4);binary+=b'\0'*(-len(binary)%4)
    path.write_bytes(struct.pack('<III',0x46546c67,2,12+8+len(header)+8+len(binary))+
                     struct.pack('<II',len(header),0x4e4f534a)+header+struct.pack('<II',len(binary),0x004e4942)+binary)


def simple_case(tmp_path,solids):
    source=tmp_path/'scene.glb';write_glb(source,solids)
    meta=dict(source_scene=str(source),config=dict(length=2.,width=2.),raster=dict(floor_y=0.,origin_x=0.,origin_y=0.))
    manifest=tmp_path/'scene.json';manifest.write_text(json.dumps(meta))
    return dict(scene_manifest=str(manifest),source_scene=str(source))


def test_box_band_includes_caps_but_not_floor_or_overhead(tmp_path):
    case=simple_case(tmp_path,[dict(id='floor',kind='box',center=[1,0,-.05],size=[2,2,.1]),
        dict(id='lowbox',kind='box',center=[1,0,.2],size=[.2,.2,.1]),
        dict(id='overhead',kind='box',center=[.5,.5,.8],size=[.2,.2,.1])])
    band=build_case_band(case)
    assert not band.raster.is_free(np.array([[1.,0.]]))[0]
    assert band.raster.is_free(np.array([[.5,.5],[.4,-.4]])).all()
    band.save(tmp_path/'saved');loaded=MeshBandRaster.load(tmp_path/'saved')
    np.testing.assert_array_equal(loaded.occupied,band.occupied)
    assert loaded.to_world((.2,0),(1.5,0)).goal_xy==(1.5,0)


def test_vertical_thin_wall_projection_is_not_dropped(tmp_path):
    case=simple_case(tmp_path,[dict(id='wall',kind='box',center=[1,0,.6],size=[.002,1.,1.2])])
    band=build_case_band(case)
    assert not band.raster.is_free(np.array([[1.,.3]]))[0]
    assert band.raster.is_free(np.array([[.8,.3]])).all()


def test_slanted_triangle_clips_to_closed_band_and_conservative_cells():
    p=clip_height(np.array([[0,0,0],[1,0,1],[0,1,1.]]),.2,.3)
    assert len(p)==4 and p[:,2].min()>=.2-1e-12 and p[:,2].max()<=.3+1e-12
    axes=np.arange(0,1.01,.1);occ=np.zeros((11,11),bool)
    mark_polygon(occ,axes,axes,np.array([[.05,0],[.05,1],[.05,.5]]),.1)
    # A wall on a cell boundary intersects BOTH adjacent closed cell squares.
    assert occ[:,0].all() and occ[:,1].all() and not occ[:,2:].any()


def test_stage_axes_from_config_and_default_identity(tmp_path):
    np.testing.assert_allclose(stage_asset_rotation()[0],np.eye(3))
    path=tmp_path/'dataset.json';path.write_text(json.dumps({'stages':{'default_attributes':{'up':[0,0,1],'front':[0,1,0]}}}))
    matrix,_=stage_asset_rotation(path)
    np.testing.assert_allclose(matrix,[[1,0,0],[0,0,1],[0,-1,0]])
    np.testing.assert_allclose(matrix@[2,3,4],[2,4,-3])


def test_invalid_stage_axis_does_not_silently_produce_empty_map(tmp_path):
    path=tmp_path/'bad-dataset.json'
    path.write_text(json.dumps({'stages':{'default_attributes':{'up':[0,float('nan'),0]}}}))
    with pytest.raises(ValueError,match='up/front'):stage_asset_rotation(path)


def test_node_trs_and_column_major_matrix_agree():
    node=dict(translation=[1,2,3],rotation=[0,0,np.sqrt(.5),np.sqrt(.5)],scale=[2,3,4])
    trs=node_transform(node);matrix=node_transform({'matrix':trs.T.ravel().tolist()})
    np.testing.assert_allclose(matrix,trs)
    np.testing.assert_allclose((matrix@np.array([1,0,0,1]))[:3],[1,4,3],atol=1e-12)


def test_strided_positions_indices_and_parent_transform(tmp_path):
    positions=np.array([[0,0,0,11,22],[1,0,0,11,22],[0,1,0,11,22]],'<f4')
    binary=positions.tobytes()+np.array([0,1,2],'<u2').tobytes()
    d=dict(scene=0,scenes=[dict(nodes=[0])],nodes=[dict(translation=[2,3,4],children=[1]),dict(mesh=0,scale=[2,2,2])],
       meshes=[dict(primitives=[dict(attributes={'POSITION':0},indices=1)])],
       bufferViews=[dict(buffer=0,byteOffset=0,byteLength=60,byteStride=20),dict(buffer=0,byteOffset=60,byteLength=6)],
       accessors=[dict(bufferView=0,componentType=5126,count=3,type='VEC3'),dict(bufferView=1,componentType=5123,count=3,type='SCALAR')])
    path=tmp_path/'mesh.glb';glb(path,d,binary)
    triangles=list(StaticGLB(path).triangles())
    np.testing.assert_allclose(triangles[0],[[[2,3,4],[4,3,4],[2,5,4]]])


def test_unsupported_required_extensions_fail_explicitly(tmp_path):
    path=tmp_path/'bad.glb';glb(path,dict(extensionsRequired=['KHR_draco_mesh_compression']),b'\0'*4)
    with pytest.raises(UnsupportedGeometry,match='extensions'):StaticGLB(path)


def test_accessor_overrun_rejected(tmp_path):
    d=dict(bufferViews=[dict(buffer=0,byteLength=4)],accessors=[dict(bufferView=0,componentType=5126,count=3,type='VEC3')])
    path=tmp_path/'bad.glb';glb(path,d,b'\0'*4)
    with pytest.raises(ValueError,match='exceeds'):StaticGLB(path).accessor(0)
