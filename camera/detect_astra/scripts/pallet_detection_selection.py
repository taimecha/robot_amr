"""Suppress duplicate pallet/Box detections and enforce loaded green-pallet rules."""
import math

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None
    np = None

PALLET_CLASSES = ('pallets', 'emty pallet')
BOX_CLASSES = ('box',)
# Count only candidates that can qualify semantic acquisition. A weak false
# positive must not veto a separate, otherwise valid pallet indefinitely.
MIN_PALLET_CONFIDENCE = .75
MIN_LOADED_PALLET_CONFIDENCE = .65
MIN_BOX_CONFIDENCE = .68
# Measured on Astra Pro real lab captures: green pallet = 39-80%, wood pallet = 0.1%.
MIN_GREEN_RATIO = .15


def _valid_box(box):
    return (len(box) == 4
            and all(math.isfinite(float(v)) for v in box)
            and float(box[2]) > float(box[0])
            and float(box[3]) > float(box[1]))


def _box_iou(a, b):
    inter = (max(0., min(float(a[2]), float(b[2])) - max(float(a[0]), float(b[0])))
             * max(0., min(float(a[3]), float(b[3])) - max(float(a[1]), float(b[1]))))
    if inter <= 0.:
        return 0.
    union = ((float(a[2]) - float(a[0])) * (float(a[3]) - float(a[1]))
             + (float(b[2]) - float(b[0])) * (float(b[3]) - float(b[1]))
             - inter)
    return inter / union if union > 0. else 0.


def unique_class_indices(boxes, classes, confidence, names, allowed_classes, min_confidence):
    candidates = [i for i, cls in enumerate(classes)
                  if names[int(cls)].strip().lower() in allowed_classes]
    candidates.sort(key=lambda i: float(confidence[i]), reverse=True)
    kept = []
    for i in candidates:
        box = boxes[i]
        score = float(confidence[i])
        if (not _valid_box(box)
                or not math.isfinite(score)
                or not min_confidence <= score <= 1.):
            continue
        if any(_box_iou(box, boxes[j]) >= .8 for j in kept):
            continue
        kept.append(i)
    return kept


def unique_pallet_indices(boxes, classes, confidence, names):
    return unique_class_indices(boxes, classes, confidence, names,
                                PALLET_CLASSES, MIN_PALLET_CONFIDENCE)


def box_on_pallet(box_xyxy, pallet_xyxy):
    """Return True when a detected Box rests on / overlaps the top of a pallet."""
    if not (_valid_box(box_xyxy) and _valid_box(pallet_xyxy)):
        return False
    bx1, by1, bx2, by2 = map(float, box_xyxy)
    px1, py1, px2, py2 = map(float, pallet_xyxy)
    bw, bh = bx2 - bx1, by2 - by1
    pw, ph = px2 - px1, py2 - py1
    horiz_overlap = max(0., min(bx2, px2) - max(bx1, px1))
    if horiz_overlap / min(bw, pw) < .35:
        return False
    # Image Y grows downward: the box bottom should sit near/on the pallet deck
    # (neither floating far above on a shelf nor on the floor in front/below).
    if by2 < py1 - .35 * ph or by2 > py2 + .12 * ph:
        return False
    b_cy = .5 * (by1 + by2)
    p_cy = .5 * (py1 + py2)
    if b_cy > p_cy + .15 * ph:
        return False
    if by1 >= py1 + .50 * ph:
        return False
    return True


def measure_pallet_green_ratio(image_bgr, pallet_xyxy, pallet_mask=None, box_xyxys=()):
    """Fraction of pallet pixels matching painted green (excluding overlapping Box)."""
    if image_bgr is None or cv2 is None or np is None or not _valid_box(pallet_xyxy):
        return None
    h, w = image_bgr.shape[:2]
    px1 = max(0, min(w - 1, int(math.floor(float(pallet_xyxy[0])))))
    py1 = max(0, min(h - 1, int(math.floor(float(pallet_xyxy[1])))))
    px2 = max(px1 + 1, min(w, int(math.ceil(float(pallet_xyxy[2])))))
    py2 = max(py1 + 1, min(h, int(math.ceil(float(pallet_xyxy[3])))))
    roi_bgr = image_bgr[py1:py2, px1:px2]
    if roi_bgr.size == 0:
        return 0.0
    if pallet_mask is not None and pallet_mask.shape[:2] == (h, w):
        sel = pallet_mask[py1:py2, px1:px2] > 0
    else:
        sel = np.ones((py2 - py1, px2 - px1), dtype=bool)
    if box_xyxys:
        no_box = sel.copy()
        for box in box_xyxys:
            if not _valid_box(box):
                continue
            bx1 = max(0, int(math.floor(float(box[0]))) - px1)
            by1 = max(0, int(math.floor(float(box[1]))) - py1)
            bx2 = min(px2 - px1, int(math.ceil(float(box[2]))) - px1)
            by2 = min(py2 - py1, int(math.ceil(float(box[3]))) - py1)
            if bx2 > bx1 and by2 > by1:
                no_box[by1:by2, bx1:bx2] = False
        if int(no_box.sum()) >= 50:
            sel = no_box
    pixel_count = int(sel.sum())
    if pixel_count == 0:
        return 0.0
    hsv = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HSV)
    H = hsv[:, :, 0][sel]
    S = hsv[:, :, 1][sel]
    V = hsv[:, :, 2][sel]
    B = roi_bgr[:, :, 0][sel].astype(np.int16)
    G = roi_bgr[:, :, 1][sel].astype(np.int16)
    R = roi_bgr[:, :, 2][sel].astype(np.int16)
    green = (
        (H >= 35) & (H <= 95) & (S >= 28) & (V >= 25) & (V <= 230)
        & ((G - R) >= 8) & ((G - B) >= 6) & (G >= 40)
    )
    return float(green.mean())


def evaluate_loaded_pallet_scene(boxes, classes, confidence, names,
                                 require_cargo=True,
                                 require_green=False,
                                 image_bgr=None,
                                 masks=None,
                                 min_pallet_confidence=None,
                                 min_box_confidence=MIN_BOX_CONFIDENCE,
                                 min_green_ratio=MIN_GREEN_RATIO):
    """Classify a YOLO frame and enforce cargo (Box on pallet) and optional green-pallet rules."""
    if min_pallet_confidence is None:
        min_pallet_confidence = (MIN_LOADED_PALLET_CONFIDENCE
                                 if require_cargo else MIN_PALLET_CONFIDENCE)
    pallet_indices = unique_class_indices(boxes, classes, confidence, names,
                                          PALLET_CLASSES, min_pallet_confidence)
    box_indices = unique_class_indices(boxes, classes, confidence, names,
                                       BOX_CLASSES, min_box_confidence)
    pallet_cargo_map = {
        pi: [bi for bi in box_indices if box_on_pallet(boxes[bi], boxes[pi])]
        for pi in pallet_indices
    }
    pallet_green_ratio = {}
    pallet_is_green = {}
    for pi in pallet_indices:
        pmask = masks[pi] if (masks is not None and pi < len(masks)) else None
        matched_boxes = [boxes[bi] for bi in pallet_cargo_map[pi]]
        ratio = measure_pallet_green_ratio(image_bgr, boxes[pi], pmask, matched_boxes)
        pallet_green_ratio[pi] = ratio
        pallet_is_green[pi] = (ratio is not None and ratio >= min_green_ratio)

    loaded_indices = [pi for pi in pallet_indices if pallet_cargo_map[pi]]
    if require_cargo and require_green:
        eligible_indices = [pi for pi in loaded_indices if pallet_is_green.get(pi, False)]
    elif require_cargo:
        eligible_indices = list(loaded_indices)
    elif require_green:
        eligible_indices = [pi for pi in pallet_indices if pallet_is_green.get(pi, False)]
    else:
        eligible_indices = list(pallet_indices)

    eligible_set = set(eligible_indices)
    pallet_set = set(pallet_indices)
    box_set = set(box_indices)
    all_detections = []
    for i, cls in enumerate(classes):
        score = float(confidence[i])
        box = boxes[i]
        if not (math.isfinite(score) and _valid_box(box)):
            continue
        raw_name = str(names[int(cls)])
        key = raw_name.strip().lower()
        role = ('pallet' if key in PALLET_CLASSES
                else 'box' if key in BOX_CLASSES
                else 'other')
        entry = dict(
            class_name=raw_name,
            role=role,
            confidence=score,
            bbox_xyxy=[float(v) for v in box],
            qualified=(i in pallet_set if role == 'pallet'
                       else i in box_set if role == 'box'
                       else False),
            eligible=i in eligible_set,
        )
        if role == 'pallet':
            entry['has_cargo'] = bool(pallet_cargo_map.get(i))
            entry['matched_box_count'] = len(pallet_cargo_map.get(i, ()))
            if i in pallet_green_ratio and pallet_green_ratio[i] is not None:
                entry['green_ratio'] = round(pallet_green_ratio[i], 3)
                entry['is_green'] = bool(pallet_is_green[i])
                entry['color'] = 'green' if pallet_is_green[i] else 'other'
        all_detections.append(entry)

    accepted = len(eligible_indices) == 1
    green_pallet_count = sum(1 for pi in pallet_indices if pallet_is_green.get(pi, False))
    green_loaded_count = sum(1 for pi in loaded_indices if pallet_is_green.get(pi, False))
    rejection_code = ''
    rejection_reason = ''
    if not accepted:
        if len(eligible_indices) > 1:
            rejection_code = 'MULTIPLE_LOADED_PALLETS' if require_cargo else 'MULTIPLE_PALLETS'
            rejection_reason = (
                f'Từ chối: phát hiện {len(eligible_indices)} pallet xanh có hàng trong khung hình; chỉ cho phép 1 pallet duy nhất.'
                if (require_cargo and require_green) else
                f'Từ chối: phát hiện {len(eligible_indices)} pallet có hàng trong khung hình; chỉ cho phép 1 pallet duy nhất.'
                if require_cargo else
                f'expected one pallet with confidence >= {MIN_PALLET_CONFIDENCE:.2f}, found {len(eligible_indices)}'
            )
        elif require_green and require_cargo:
            if loaded_indices and green_loaded_count == 0:
                rejection_code = 'NON_GREEN_PALLET'
                rejection_reason = 'Từ chối: phát hiện pallet có hàng nhưng không phải pallet màu xanh lá (chỉ chấp nhận pallet xanh có hàng).'
            elif pallet_indices and green_pallet_count == 0:
                rejection_code = 'NON_GREEN_PALLET'
                rejection_reason = 'Từ chối: chỉ phát hiện pallet màu khác (không có pallet xanh lá có hàng).'
            elif green_pallet_count > 0 and not box_indices:
                rejection_code = 'EMPTY_PALLET_NO_BOX'
                rejection_reason = 'Từ chối: phát hiện pallet xanh trống (không có hàng Box trên pallet).'
            elif green_pallet_count > 0 and box_indices:
                rejection_code = 'BOX_NOT_ON_PALLET'
                rejection_reason = 'Từ chối: có pallet xanh và có Box nhưng Box không nằm trên pallet xanh.'
            elif not pallet_indices and box_indices:
                rejection_code = 'BOX_WITHOUT_PALLET'
                rejection_reason = 'Từ chối: chỉ phát hiện thùng hàng (Box), không có pallet xanh bên dưới.'
            else:
                rejection_code = 'NO_LOADED_PALLET'
                rejection_reason = (
                    f'Từ chối: không phát hiện pallet xanh có hàng đạt ngưỡng tin cậy '
                    f'(pallet >= {min_pallet_confidence:.2f}, Box >= {min_box_confidence:.2f}).'
                )
        elif require_cargo:
            if pallet_indices and not box_indices:
                rejection_code = 'EMPTY_PALLET_NO_BOX'
                rejection_reason = 'Từ chối: phát hiện pallet trống (không có hàng Box trên pallet).'
            elif pallet_indices and box_indices:
                rejection_code = 'BOX_NOT_ON_PALLET'
                rejection_reason = 'Từ chối: có pallet và có Box nhưng Box không nằm trên pallet.'
            elif not pallet_indices and box_indices:
                rejection_code = 'BOX_WITHOUT_PALLET'
                rejection_reason = 'Từ chối: chỉ phát hiện thùng hàng (Box), không có pallet bên dưới.'
            else:
                rejection_code = 'NO_LOADED_PALLET'
                rejection_reason = (
                    f'Từ chối: không phát hiện pallet có hàng đạt ngưỡng tin cậy '
                    f'(pallet >= {min_pallet_confidence:.2f}, Box >= {min_box_confidence:.2f}).'
                )
        elif require_green:
            rejection_code = 'NON_GREEN_PALLET' if pallet_indices else 'NO_PALLET'
            rejection_reason = (
                'Từ chối: không phải pallet màu xanh lá.' if pallet_indices
                else f'expected one green pallet with confidence >= {MIN_PALLET_CONFIDENCE:.2f}, found 0'
            )
        else:
            rejection_code = 'NO_PALLET'
            rejection_reason = f'expected one pallet with confidence >= {MIN_PALLET_CONFIDENCE:.2f}, found 0'

    return dict(
        accepted=accepted,
        require_cargo=bool(require_cargo),
        require_green=bool(require_green),
        eligible_indices=eligible_indices,
        pallet_indices=pallet_indices,
        box_indices=box_indices,
        pallet_cargo_map=pallet_cargo_map,
        pallet_green_ratio=pallet_green_ratio,
        pallet_is_green=pallet_is_green,
        all_detections=all_detections,
        pallet_count=len(pallet_indices),
        box_count=len(box_indices),
        loaded_pallet_count=len(loaded_indices),
        green_pallet_count=green_pallet_count,
        green_loaded_pallet_count=green_loaded_count,
        rejection_code=rejection_code,
        rejection_reason=rejection_reason,
    )
