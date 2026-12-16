; Setting the breakfast table (config/scene.yaml): the domain of the task planner kitchen_planner.py.
;
; The robot carries one item at a time from where it is kept (the fridge, a drawer, the bread box,
; the cupboard) to its spot on the island. Before it takes anything out of a storage place it looks
; into it (inspect), so it knows what is there before it starts. Every island spot is set from the
; island's standing pose (scene.yaml table_layout: placement assumption).
;
; Costs: driving costs the distance between the two standing poses, in centimetres (Fast Downward
; takes whole-number costs only). Looking, taking out and setting down cost nothing: every plan for
; the same request has the same number of them, so the cheapest plan is the shortest drive.
;
; The problem files (written by kitchen_planner.py for every call, saved with the run's logs)
; declare only the items to serve, the places the robot may drive to and the distances between them.

(define (domain breakfast)
  (:requirements :typing :equality :negative-preconditions :disjunctive-preconditions
                 :universal-preconditions :action-costs)

  (:types place spot item)

  (:constants island - place)        ; where the robot stands to set every spot on the island

  (:predicates
    (robot-at ?p - place)            ; the robot stands at the standing pose of ?p
    (stored ?i - item ?p - place)    ; ?i is (still) kept at storage place ?p
    (holding ?i - item)              ; ?i is in the robot's hand
    (hand-empty)                     ; the robot carries nothing (it carries with one hand)
    (on ?i - item ?s - spot)         ; ?i stands on island spot ?s
    (wanted-at ?i - item ?s - spot)  ; ?s is the spot of ?i on the island (from the request)
    (perishable ?i - item)           ; ?i goes off: it has a best-before date (scene.yaml facts: expiry)
    (inspected ?p - place)           ; the robot has looked into ?p and knows what is there
    (placed ?i - item)               ; ?i is on its spot
    (perishables-last))              ; the condition "perishables last" applies; kitchen_planner.py
                                     ; leaves it out of the initial state to plan without it

  (:functions
    (distance ?from ?to - place) - number   ; centimetres between the two standing poses
    (total-cost) - number)

  ;; Drive from one standing pose to another.
  (:action drive
    :parameters (?from ?to - place)
    :precondition (and (robot-at ?from) (not (= ?from ?to)))
    :effect (and (not (robot-at ?from)) (robot-at ?to)
                 (increase (total-cost) (distance ?from ?to))))

  ;; Look into a storage place: which of the items kept there are there.
  (:action inspect
    :parameters (?p - place)
    :precondition (robot-at ?p)
    :effect (inspected ?p))

  ;; Take an item out of its storage place into the hand: only from a place the robot has looked
  ;; into, and with the hand empty. "Perishables last": a perishable item only once every item
  ;; that does not go off is on its spot, so the perishables stay cold as long as possible. (The
  ;; problem declares only the items to serve, so ?o ranges over the wanted items.)
  (:action take-out
    :parameters (?i - item ?p - place)
    :precondition (and (robot-at ?p) (inspected ?p) (stored ?i ?p) (hand-empty)
                       (imply (and (perishable ?i) (perishables-last))
                              (forall (?o - item) (or (perishable ?o) (placed ?o)))))
    :effect (and (not (stored ?i ?p)) (not (hand-empty)) (holding ?i)))

  ;; Set the carried item down on its spot on the island. (Named set-down, not place: Unified
  ;; Planning refuses an action that has the name of a type.)
  (:action set-down
    :parameters (?i - item ?s - spot)
    :precondition (and (robot-at island) (holding ?i) (wanted-at ?i ?s))
    :effect (and (not (holding ?i)) (hand-empty) (on ?i ?s) (placed ?i)))
)
