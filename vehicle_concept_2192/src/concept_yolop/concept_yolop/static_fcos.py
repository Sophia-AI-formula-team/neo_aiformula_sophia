"""Keep FCOS candidates on the GPU graph until a single variable-size gather.

Use the same FCOS scores, strictly greater threshold, per-scale top-k, box
decoder, clipping and batched NMS. Ambiguous score order uses torchvision.
"""
import torch
from torchvision.ops import boxes as box_ops


def fixed_candidates(model,batch,fixed,grid):
    sizes,anchors=grid
    pred=fixed[3]
    detector=model.detector
    threshold=detector.score_thresh
    score=[]; label=[]; box=[]; ambiguous=[]
    arrays=[p[0].split(sizes) for p in (pred['cls_logits'],pred['bbox_regression'],pred['bbox_ctrness'])]
    for logits,reg,ctr,anchors_i in zip(*arrays,anchors[0]):
        nc=logits.shape[-1]
        q=torch.sqrt(torch.sigmoid(logits)*torch.sigmoid(ctr)).flatten()
        k=min(detector.topk_candidates,q.shape[0])
        # Include the first discarded score. A tie at k can otherwise admit
        # a different box when changing the order of threshold and top-k.
        v,idx=q.topk(min(k+1,q.shape[0]))
        tie=((v[:-1]==v[1:]) & (v[:-1]>threshold)).any()
        ambiguous.append(tie | ~torch.isfinite(v).all())
        keep=idx[:k]
        a=torch.div(keep,nc,rounding_mode='floor')
        decoded=detector.box_coder.decode(reg.index_select(0,a), anchors_i.index_select(0,a))
        box.append(box_ops.clip_boxes_to_image(decoded,batch.image_sizes[0]))
        score.append(v[:k])
        label.append(keep%nc)
    scores=torch.cat(score)
    return torch.cat(box),scores,torch.cat(label),scores>threshold,torch.stack(ambiguous).any()


def finish(model,batch,native,fixed,grid,proposals):
    boxes,scores,labels,mask,ambiguous=proposals
    if bool(ambiguous):
        return model.decode_detections(batch,native,fixed,grid),True
    selected=torch.where(mask)[0]
    boxes,scores,labels=[t.index_select(0,selected) for t in (boxes,scores,labels)]
    detector=model.detector
    keep=box_ops.batched_nms(boxes,scores,labels,detector.nms_thresh)[:detector.detections_per_img]
    outputs=[dict(boxes=boxes[keep], scores=scores[keep], labels=model.label_map[labels[keep]])]
    return (fixed[0],fixed[1],detector.transform.postprocess(outputs,batch.image_sizes,[native])[0]),False
