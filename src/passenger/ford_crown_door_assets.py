"""Pinned CARLA 0.9.15 Ford Crown cooked metadata, read-only.

Limited UE4.26 tagged-property/reference-skeleton decoder, not a runtime pose
or door-state observer. Output ALWAYS lists missing live/assembly evidence.
A changed asset requires a new decoder review; never guess offsets on it.
"""
from pathlib import Path
import hashlib
import math
import struct


PINNED_SHA256={
    'BP_Ford_Crown.uasset':'e45440f06681692460915965686cbf2f96927d2b8b74b9f6981bcaeda886e8e6',
    'BP_Ford_Crown.uexp':'698063fb19ab30d4a29de3dc53051ba90909cf81623132c91edcc773b72faa94',
    'SM_Ford_CrownDoor_Rear_R.uasset':'732d96d50752ddb1394347cba665a56291f9e24fe136ef904d29b52ed2a52521',
    'SM_Ford_CrownDoor_Rear_R.uexp':'d837ae641d377230cd329c900f9c7fac4eef3826acf57e8becd8580ac144b450',
    'SK_Ford_Crown.uasset':'ad10455ba51a371c1aa14348d5f1f10d41ff84cad42b88cf903c7174a76061a5',
    'SK_Ford_Crown.uexp':'f81267791b71711d5c619ddb4308e1f28784d56c25ee88b974609be866d8c81e',
}


class _Asset:
    def __init__(self,folder,name):
        p=Path(folder)/(name+'.uasset');self.header=p.read_bytes();self.data=p.with_suffix('.uexp').read_bytes()
        for suffix,b in (('.uasset',self.header),('.uexp',self.data)):
            if hashlib.sha256(b).hexdigest()!=PINNED_SHA256[name+suffix]:raise ValueError('FORD_ASSET_CHANGED_REVIEW_DECODER')
        if struct.unpack_from('<Ii',self.header)!=(0x9e2a83c1,-7):raise ValueError('UNSUPPORTED_COOKED_ASSET_LAYOUT')
        count,offset=struct.unpack_from('<ii',self.header,41);self.names=[]
        for _ in range(count):
            size=struct.unpack_from('<i',self.header,offset)[0];offset+=4
            if not 0<size<5000:raise ValueError('INVALID_NAME_TABLE')
            self.names.append(self.header[offset:offset+size-1].decode());offset+=size+4
    def fname(self,data,pos):
        i,n=struct.unpack_from('<ii',data,pos)
        if not 0<=i<len(self.names):raise ValueError('INVALID_FNAME')
        return self.names[i]+('_'+str(n-1)if n else'')
    def exports(self):
        count,start=struct.unpack_from('<ii',self.header,57);end=struct.unpack_from('<i',self.header,73)[0]
        if end-start!=104*count:raise ValueError('EXPORT_LAYOUT_MISMATCH')
        out=[]
        for i in range(count):
            p=start+104*i;size,offset=struct.unpack_from('<qq',self.header,p+28);offset-=len(self.header)
            if not 0<=offset<=offset+size<=len(self.data):raise ValueError('INVALID_EXPORT_BOUNDS')
            out.append(dict(id=i+1,name=self.fname(self.header,p+16),start=offset,end=offset+size))
        return out
    def tag(self,pos):
        name=self.fname(self.data,pos)
        if name=='None':return None,pos+8
        typ=self.fname(self.data,pos+8);size,index=struct.unpack_from('<ii',self.data,pos+16);p=pos+24;meta={}
        if typ=='StructProperty':meta['struct']=self.fname(self.data,p);p+=24
        elif typ in ('ByteProperty','EnumProperty'):meta['enum']=self.fname(self.data,p);p+=8
        elif typ=='BoolProperty':meta['bool']=bool(self.data[p]);p+=1
        elif typ=='ArrayProperty':meta['inner']=self.fname(self.data,p);p+=8
        elif typ not in ('FloatProperty','IntProperty','NameProperty','ObjectProperty','StrProperty'):
            raise ValueError('UNSUPPORTED_TAG_TYPE '+typ)
        flag=self.data[p]
        if flag not in (0,1):raise ValueError('INVALID_PROPERTY_GUID')
        p+=1+16*flag
        if not 0<=size<=len(self.data)-p:raise ValueError('INVALID_PROPERTY_SIZE')
        value=None
        if typ=='FloatProperty'and size==4:value=struct.unpack_from('<f',self.data,p)[0]
        if typ=='ObjectProperty'and size==4:value=struct.unpack_from('<i',self.data,p)[0]
        if typ=='NameProperty'and size==8:value=self.fname(self.data,p)
        if typ=='StructProperty'and meta['struct']in ('Vector','Rotator','Quat'):
            count=4 if meta['struct']=='Quat'else 3
            if size==4*count:value=struct.unpack_from('<'+str(count)+'f',self.data,p)
            elif name!='VertexData':raise ValueError('INVALID_NATIVE_STRUCT_SIZE')
        return dict(name=name,type=typ,payload=p,size=size,value=value,**meta),p+size
    def properties(self,start,end):
        out=[];pos=start
        while pos<end:
            p,pos=self.tag(pos)
            if p is None:break
            out.append(p)
        return out
    def prop(self,properties,name):return next(p for p in properties if p['name']==name)


def inspect_ford_crown_assets(folder):
    mesh=_Asset(folder,'SM_Ford_CrownDoor_Rear_R');bp=_Asset(folder,'BP_Ford_Crown');sk=_Asset(folder,'SK_Ford_Crown')
    main=next(e for e in mesh.exports()if e['name']=='SM_Ford_CrownDoor_Rear_R')
    props=mesh.properties(main['start'],main['end']);bounds=mesh.prop(props,'ExtendedBounds')
    if bounds['struct']!='BoxSphereBounds':raise ValueError('MESH_BOUND_TYPE_MISMATCH')
    fields=mesh.properties(bounds['payload'],bounds['payload']+bounds['size']);origin=mesh.prop(fields,'Origin')['value'];extent=mesh.prop(fields,'BoxExtent')['value']
    body=next(e for e in mesh.exports()if e['name']=='BodySetup_0');props=mesh.properties(body['start'],body['end']);agg=mesh.prop(props,'AggGeom');parts=mesh.properties(agg['payload'],agg['payload']+agg['size']);convex=mesh.prop(parts,'ConvexElems')
    count=struct.unpack_from('<i',mesh.data,convex['payload'])[0]
    if count!=1:raise ValueError('CONVEX_LAYOUT_REVIEW_REQUIRED')
    element,end=mesh.tag(convex['payload']+4)
    if element['struct']!='KConvexElem':raise ValueError('CONVEX_TYPE_MISMATCH')
    fields=mesh.properties(element['payload'],end);verts=mesh.prop(fields,'VertexData');n=struct.unpack_from('<i',mesh.data,verts['payload'])[0];array,end=mesh.tag(verts['payload']+4)
    if array['struct']!='Vector'or array['size']!=12*n:raise ValueError('CONVEX_VERTEX_LAYOUT_MISMATCH')
    vertices=[struct.unpack_from('<3f',mesh.data,array['payload']+i*12)for i in range(n)]
    tr=mesh.prop(fields,'Transform');tp=mesh.properties(tr['payload'],tr['payload']+tr['size']);transform={p['name']:p['value']for p in tp}
    if transform!={'Rotation':(0.,0.,0.,1.),'Translation':(0.,0.,0.),'Scale3D':(1.,1.,1.)}:raise ValueError('CONVEX_TRANSFORM_REVIEW_REQUIRED')
    # Locate the native mesh reference skeleton with both bone and pose counts.
    # Do NOT use shared Skeleton reference rotations, which differ on this car.
    sig=struct.pack('<iiii',9,sk.names.index('Vehicle_Base'),0,-1);start=sk.data.find(sig)
    if start<0 or sk.data.find(sig,start+1)>=0:raise ValueError('REFERENCE_SKELETON_NOT_UNIQUE')
    bones=[struct.unpack_from('<iii',sk.data,start+4+12*i)for i in range(9)];poses=start+4+108
    if struct.unpack_from('<i',sk.data,poses)[0]!=9:raise ValueError('REFERENCE_POSE_COUNT_MISMATCH')
    index=next(i for i,(name,num,parent)in enumerate(bones)if sk.names[name]=='Door_Rear_Right'and num==0 and parent==0)
    ref=struct.unpack_from('<10f',sk.data,poses+4+40*index)
    if not all(math.isfinite(v)for v in ref)or abs(sum(x*x for x in ref[:4])-1)>1e-6 or ref[7:]!=(1.,1.,1.):raise ValueError('REFERENCE_TRANSFORM_INVALID')
    # Actual RR mesh and constraint templates must attach to the same socket.
    exports=bp.exports();rr=next(e for e in exports if e['name']=='Door_RR_GEN_VARIABLE');joint=next(e for e in exports if e['name']=='PhysConst_RR_GEN_VARIABLE');attachments=[];required_parts=['Door_RR']
    rrprops=bp.properties(rr['start'],rr['end']);ref=bp.prop(rrprops,'StaticMesh')['value']
    imports,offset=struct.unpack_from('<ii',bp.header,65)
    if not ref<0 or not 0<=-ref-1<imports or bp.fname(bp.header,offset+28*(-ref-1)+20)!='SM_Ford_CrownDoor_Rear_R':
        raise ValueError('RR_MESH_REFERENCE_MISMATCH')
    # Recover mesh reference pose again; object references must not replace it.
    bone_ref=struct.unpack_from('<10f',sk.data,poses+4+40*index)
    for e in exports:
        if not e['name'].startswith('SCS_Node'):continue
        props=bp.properties(e['start'],e['end']);values={p['name']:p['value']for p in props}
        if values.get('ComponentTemplate')in (rr['id'],joint['id']):
            if values.get('AttachToName')!='Door_Rear_Right'or values.get('ParentComponentOrVariableName')!='VehicleMesh':raise ValueError('SOCKET_ATTACHMENT_CHANGED')
            attachments.append(values['InternalVariableName'])
            if values['InternalVariableName']=='Door_RR':
                child=bp.prop(props,'ChildNodes');nchildren=struct.unpack_from('<i',bp.data,child['payload'])[0]
                if child['size']!=4+4*nchildren:raise ValueError('SCS_CHILD_LAYOUT_MISMATCH')
                for i in range(nchildren):
                    eid=struct.unpack_from('<i',bp.data,child['payload']+4+4*i)[0]
                    node=next(e for e in exports if e['id']==eid)
                    values_child=bp.properties(node['start'],node['end'])
                    required_parts.append(bp.prop(values_child,'InternalVariableName')['value'])
    if set(attachments)!={'Door_RR','PhysConst_RR'}:raise ValueError('RR_ATTACHMENTS_UNCONFIRMED')
    def nested(props,path):
        p=bp.prop(props,path[0])
        return p if len(path)==1 else nested(bp.properties(p['payload'],p['payload']+p['size']),path[1:])
    jp=bp.properties(joint['start'],joint['end'])
    limit=nested(jp,('ConstraintInstance','ProfileInstance','ConeLimit','Swing1LimitDegrees'))['value']
    offset=nested(jp,('ConstraintInstance','AngularRotationOffset'))['value']
    return dict(state='DOOR_STATE_UNCONFIRMED',model='vehicle.ford.crown',door='RR',
        asset_sha256=dict(PINNED_SHA256),units='UE_CENTIMETRES_METADATA',
        mesh_origin_cm=origin,mesh_extent_cm=extent,collision_hulls_cm=[vertices],
        reference_bone=dict(name='Door_Rear_Right',quaternion_xyzw=bone_ref[:4],translation_cm=bone_ref[4:7],scale=bone_ref[7:],
                            source='ACTUAL_SK_FORD_CROWN_MESH_REFERENCE_NOT_SHARED_SKELETON_OR_LIVE_POSE'),
        attachments=attachments,moving_parts_required=required_parts,collision_parts_decoded=['Door_RR'],constraint_metadata=dict(swing1_limit_degrees=limit,angular_rotation_offset=offset),
        validation_issues=['RUNTIME_SOCKET_TRANSFORM_UNOBSERVED','ACTUAL_OPEN_RANGE_AND_MOTION_HORIZON_UNOBSERVED',
            'RR_CHILD_GLASS_AND_ALL_COLLISION_COMPONENTS_UNVERIFIED','CLOSING_PINCH_GEOMETRY_UNVERIFIED'])
